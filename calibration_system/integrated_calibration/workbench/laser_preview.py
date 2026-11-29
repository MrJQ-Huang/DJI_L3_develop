"""One camera owner for live laser calibration and a bounded snapshot handoff."""
from pathlib import Path
import time
import uuid
import shutil
import cv2
import numpy as np
from PyQt5.QtCore import QTimer, Qt
from .session import CAMERAS,atomic_json,read_json,digest


def write_snapshot_mailbox(folder, request, shot, selected):
    """Only immutable frame data are consumed; this thread never calls the SDK."""
    folder=Path(folder)
    if not folder.is_dir() or folder.resolve()!=folder.absolute() or any((folder/name).is_symlink() for name in ("request.json","image.png","image.json")):
        raise ValueError("实时图像输入不允许符号链接或未知目录")
    if shot.serial!=request['serial'] or shot.serial!=selected['serial']:
        raise ValueError('相机身份与本组采集请求不一致')
    if time.monotonic()-shot.received_monotonic>1 or shot.info.get('lost_packets',0):
        raise ValueError('相机图像已过期或不完整')
    image=folder/'image.png'
    if image.exists() or (folder/'image.json').exists():raise ValueError('采集应答已存在，禁止覆盖')
    if not cv2.imwrite(str(image),shot.image):raise ValueError('相机图像写入失败')
    gray=cv2.cvtColor(shot.image,cv2.COLOR_BGR2GRAY)
    metadata=dict(capture_app='integrated_calibration_preview',request_nonce=request['request_nonce'],
        camera_serial=shot.serial,camera_model=selected['model'],settings=shot.settings,
        frame=shot.info,connection_generation=shot.generation,capture_unix_ns=shot.host_unix_ns,
        frame_host_unix_ns=shot.host_unix_ns,image_sha256=digest(image),
        image_stats=dict(mean=float(gray.mean()),min=int(gray.min()),max=int(gray.max()),p99=float(np.percentile(gray,99))),
        image_width=shot.image.shape[1],image_height=shot.image.shape[0])
    atomic_json(folder/'image.json',metadata)
    return metadata


class LaserPreviewActions:
    def update_laser_preview_layout(self):
        if not hasattr(self,'laser_preview_splitter'):return
        narrow=self.laser_preview_splitter.width()<640
        orientation=Qt.Vertical if narrow else Qt.Horizontal
        if self.laser_preview_splitter.orientation()!=orientation:
            self.laser_preview_splitter.setOrientation(orientation)
        # Leave drag room beyond both children's minimums; narrow pages scroll
        # vertically instead of reducing usable camera/cloud canvas dimensions.
        if hasattr(self,'laser_records_splitter'):
            self.laser_records_splitter.setMinimumHeight(880 if narrow else 520)
        self.laser_main_splitter.setMinimumHeight(900 if narrow else 580)
        if hasattr(self,'laser_cloud_hint'):
            self.laser_cloud_hint.hide()

    def preview_cameras(self):
        return [self.laser_selection()[0]] if self._laser_preview_mode else self.selected_cameras()

    def preview_widgets(self):
        if self._laser_preview_mode:
            return [self.laser_camera_label],[self.laser_camera_view],[self.laser_gain]
        return self.camera_labels,self.camera_views,self.gains

    def laser_preview_ready(self):
        if not self._laser_preview_mode:return False
        camera=self.laser_selection()[0];worker=self.workers.get(camera)
        if worker is None or not worker.active or worker.stopping:return False
        shot=worker.latest_frame()
        return bool(shot is not None and shot.serial==CAMERAS[camera] and shot.generation==worker.generation
                    and time.monotonic()-shot.received_monotonic<=1 and not shot.info.get('lost_packets',0))

    def toggle_laser_camera_preview(self):
        if self._laser_preview_mode and self.workers:
            self._laser_preview_wanted=False;self._pending_laser_preview_camera=None
            self.disconnect_cameras()
        else:self.start_laser_camera_preview()

    def start_laser_camera_preview(self):
        if self.busy or self._handoff is not None:raise ValueError('请等待当前任务完成')
        if not self.session:raise ValueError('请先打开标定会话')
        if not self.devices_refreshed:raise ValueError('请先刷新设备，再连接所选相机')
        camera=self.laser_selection()[0]
        self._laser_preview_wanted=True
        if self.workers:
            if self._laser_preview_mode and set(self.workers)=={camera} and all(not w.stopping for w in self.workers.values()):return
            self._pending_laser_preview_camera=camera
            self.disconnect_cameras();return
        if self.host is not None and self.host.sdk is not None:
            self.sdk=self.host.sdk;self.devices=list(self.host.cameras)
        self._laser_preview_mode=True
        def connect():
            if not self._laser_preview_wanted or self.laser_selection()[0]!=camera or self._shutdown:return
            from .window import WorkbenchWindow
            WorkbenchWindow.connect_selected(self)
        if hasattr(self,'_prepare_devices'):self._prepare_devices([CAMERAS[camera]],False,connect)
        else:connect()

    def resume_laser_preview(self):
        camera=self._pending_laser_preview_camera
        if self.workers or camera is None:return
        if self.busy or self._handoff is not None:
            QTimer.singleShot(50,self.resume_laser_preview);return
        self._pending_laser_preview_camera=None
        if self._laser_preview_wanted and self.tabs.currentIndex()==3 and self.laser_selection()[0]==camera and not self._shutdown:
            self.action(self.start_laser_camera_preview)

    def stop_laser_previews(self):
        self._laser_preview_wanted=False;self._pending_laser_preview_camera=None
        self.lidar.stop()
        if self._laser_preview_mode:self.disconnect_cameras()

    def auto_start_laser_camera(self):
        if self._shutdown or not self.lidar.active or self.tabs.currentIndex()!=3:return
        if self.busy or self._handoff is not None:
            QTimer.singleShot(50,self.auto_start_laser_camera);return
        camera=self.laser_selection()[0]
        if self.sdk is None or not any(d["serial"]==CAMERAS[camera] for d in self.devices):
            self.laser_camera_view.setText("当前相机未发现或SDK不可用；可刷新设备后连接")
            self.laser_camera_label.setText(camera+" · 未连接")
            self.notice("雷达已启动；当前相机未发现，请刷新设备后连接相机")
            return
        self.action(self.start_laser_camera_preview)

    def new_snapshot_input(self):
        root=self.session.root/'.capture_inputs'
        root.mkdir(exist_ok=True)
        if root.is_symlink():raise ValueError('采集暂存目录不能是符号链接')
        folder=root/uuid.uuid4().hex;folder.mkdir()
        self._snapshot_input=folder
        self._snapshot_requests_served=set()
        return folder

    def provide_capture_image(self,payload):
        folder=self._snapshot_input
        if folder is None or self.process is None or self._job_context is None:return
        reported=Path(payload.get('snapshot_input','')).resolve()
        if reported!=folder.resolve() or folder.is_symlink() or folder.parent.is_symlink():raise ValueError('采集请求目录与当前任务不一致')
        request=read_json(folder/'request.json')
        if not isinstance(request,dict):raise ValueError("采集请求不是JSON对象")
        nonce=request.get('request_nonce')
        if not isinstance(nonce,str):raise ValueError("采集请求标识无效")
        if payload.get('request_nonce') and payload['request_nonce']!=nonce:raise ValueError("采集请求标识不一致")
        if not nonce or nonce in self._snapshot_requests_served:return
        camera,model,_=self._job_context['laser']
        if (request.get('serial')!=CAMERAS[camera] or request.get('camera')!=camera or request.get('model')!=model):
            raise ValueError('采集请求设备与当前任务不一致')
        worker=self.workers.get(camera)
        if worker is None:raise ValueError('当前相机预览已断开')
        shot=worker.latest_frame()
        if shot is None or shot.generation!=worker.generation:raise ValueError('没有当前连接的完整图像')
        if self._snapshot_thread is not None:return
        self._snapshot_requests_served.add(nonce)
        from .window import Task
        task=Task(lambda:write_snapshot_mailbox(folder,request,shot,worker.selected),self)
        self._snapshot_thread=task
        def failed(message):
            try:atomic_json(folder/'image.json',dict(request_nonce=nonce,error=message))
            except OSError as exc:self.log("快照失败信息写入失败："+str(exc))
            self.notice('本组图像采集失败：'+message);self.log(message)
        def finished():
            if self._snapshot_thread is task:self._snapshot_thread=None
            task.deleteLater()
            if getattr(self,'_snapshot_cleanup_pending',False):self.cleanup_snapshot_input()
            self.controls()
        task.failed.connect(failed);task.finished.connect(finished)
        task.start()

    def cleanup_snapshot_input(self):
        if self._snapshot_thread is not None:
            self._snapshot_cleanup_pending=True;return
        folder,self._snapshot_input=self._snapshot_input,None
        self._snapshot_cleanup_pending=False
        if folder is not None:
            if folder.parent!=self.session.root/'.capture_inputs' or folder.is_symlink():
                raise ValueError('拒绝清理未知采集目录')
            shutil.rmtree(folder,ignore_errors=True)
