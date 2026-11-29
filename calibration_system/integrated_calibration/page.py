"""Native full-application page backed exclusively by the copied implementation."""
import time
from copy import deepcopy
from threading import Thread
from pathlib import Path

from PyQt5.QtCore import QProcess, QTimer, QSize, pyqtSignal
from PyQt5.QtWidgets import QFileDialog

from .paths import DATA_ROOT
from .workbench.window import WorkbenchWindow
from .workbench.session import CAMERAS


class IntegratedCalibrationPage(WorkbenchWindow):
    _catalog_requested = pyqtSignal(str)
    _catalog_finished = pyqtSignal(str, str, bool)
    _lidar_discovery_finished = pyqtSignal(object, object, object)

    def __init__(self, parent=None, *, log_bus=None, initial_session=None):
        self.log_bus = log_bus
        self._reserved_serials = set()
        self._retired = set()
        self._lidar_discovery_thread = None
        self._lidar_discovery_revision = 0
        self._lidar_discovery_attempted_at = None
        super().__init__(parent=parent)
        self._lidar_discovery_finished.connect(self._finish_lidar_discovery)
        self._catalog_pending = set()
        self._catalog_thread = None
        self._catalog_root = None
        self._catalog_inflight_signature = None
        self._catalog_signatures = {}
        self._catalog_timer = QTimer(self)
        self._catalog_timer.setSingleShot(True)
        self._catalog_timer.timeout.connect(self._start_catalog_update)
        self._catalog_requested.connect(self.queue_catalog_update)
        self._catalog_finished.connect(self._catalog_update_finished)
        self.lidar.status.connect(self._lidar_status)
        self.lidar.active_changed.connect(self.active_changed)
        self.lidar.frame.connect(lambda _: self.presentation_changed.emit())
        self.log_message.connect(self._forward_log)
        self.devices_enumerated.connect(self._adopt_sdk)
        self.lidar_status = self.status_label
        if initial_session:
            candidate = Path(initial_session).resolve()
            if candidate.is_relative_to(DATA_ROOT / "sessions"):
                self.restore_session(candidate)
        elif self.settings.value("last_session", ""):
            self.restore_session()
        else:
            sessions = sorted((DATA_ROOT / "sessions").glob("*/session.json"))
            if sessions:
                self.restore_session(sessions[-1].parent)

    def _forward_log(self, message):
        if self.log_bus:
            self.log_bus.append(message, "SYSTEM", context="联合标定")

    def _adopt_sdk(self, _devices):
        if self.host and self.sdk is not None and self.host.sdk is None:
            # The full application owns initialization/finalization of its SDK runtime.
            self.host.sdk = self.sdk

    def open_session(self, path, create=False):
        super().open_session(path, create=create)
        self.sync_debug_intrinsics()
        if self.isVisible():
            QTimer.singleShot(0, self.request_lidar_discovery)

    def sync_debug_intrinsics(self):
        if self.session and self.host and hasattr(self.host, "camera_intrinsics_paths"):
            for camera, ref in self.session.data["intrinsics"].items():
                self.host.camera_intrinsics_paths[CAMERAS[camera]] = self.session.resolve(ref)

    def _lidar_status(self, message):
        from .lidar.presentation import lidar_status_presentation
        state, _ = lidar_status_presentation(message)
        self.pointcloud.set_stream_state(state)
        self.lidar_status.setToolTip(message)
        self.presentation_changed.emit()

    def minimumSizeHint(self):
        return QSize(0, 0)

    def sizeHint(self):
        return QSize(900, 500)

    @property
    def camera(self):
        return next(iter(self.workers.values()), None)

    @property
    def camera_selected(self):
        return self.camera.selected if self.camera else None

    @property
    def stopping_cameras(self):
        result = {w.serial: w for w in self.workers.values() if getattr(w, "stopping", False) is True}
        result.update({serial: None for serial in self._reserved_serials})
        return result

    @property
    def lidar_controller(self):
        return self.lidar

    @property
    def lidar_view(self):
        return self.pointcloud

    @property
    def lidar_active(self):
        return self.lidar.active

    def status_summary(self):
        if self.busy:
            return "处理中", self.status_label.text(), "warning"
        if not self.session:
            return "待选择会话", "联合标定：内参、视觉外参、双雷达外参与验证", "neutral"
        failed = [m for m,e in self.session.data["laser"].items()
                  if e.get("validation_accepted") is False]
        return ("待验收" if failed else "会话已载入",
                "、".join(failed) + "验证未通过" if failed else self.visual_status(),
                "warning" if failed else "neutral")

    def has_running_processes(self):
        return self.busy or self._handoff is not None or self._snapshot_thread is not None

    def controls(self, *args):
        super().controls(*args)
        if self._handoff is not None or self.pending_capture is not None:
            self.tabs.setEnabled(False)
        self.cancel_button.setEnabled(self.busy or self._handoff is not None or self.pending_capture is not None)
        self.connect_button.setEnabled(not self.busy and not self.workers and self._handoff is None)
        self.capture_button.setEnabled(self.visual_capture_ready())

    def import_session_copy(self):
        from .migration import import_session
        if self.busy or self.workers or self.lidar.active:
            raise ValueError("先停止任务和设备，再导入会话")
        path = QFileDialog.getExistingDirectory(self, "选择源会话（只读复制）")
        if path:
            self.run_thread(lambda: import_session(path), lambda value: setattr(self, "_imported_session", value))

    def thread_finished(self):
        super().thread_finished()
        imported = getattr(self, "_imported_session", None)
        if imported:
            self._imported_session = None
            self.action(lambda: self.open_session(imported))
        self.sync_debug_intrinsics()

    def refresh_devices(self):
        # An explicit refresh takes precedence over any older background probe.
        self._lidar_discovery_revision += 1
        if self.host and self.host.sdk is not None:
            self.sdk = self.host.sdk
        super().refresh_devices()

    def request_lidar_discovery(self):
        """Verify missing LiDAR identities without occupying the calibration job."""
        if (self._shutdown or not self.session or self.busy or self._handoff is not None
                or self._lidar_discovery_thread is not None):
            return
        now = time.monotonic()
        profiles = {}
        for model, profile in self.session.data["lidar"].items():
            observed = self.lidar_discovered.get(model, {})
            current = (observed.get("configured_ip") == profile["device_ip"]
                       and observed.get("serial") == profile.get("serial"))
            if current and (observed.get("found") or
                            (self._lidar_discovery_attempted_at is not None
                             and now - self._lidar_discovery_attempted_at < 30)):
                continue
            profiles[model] = deepcopy(profile)
        if not profiles:
            return
        context = (str(self.session.root), self._lidar_discovery_revision)
        self._lidar_discovery_attempted_at = now

        def probe():
            from .workbench.device_discovery import probe_lidars
            try:
                result = probe_lidars(profiles)
            except Exception as exc:
                result = {model: dict(found=False, device_ip=None,
                          configured_ip=p["device_ip"], serial=p.get("serial"), error=str(exc))
                          for model, p in profiles.items()}
            try:
                self._lidar_discovery_finished.emit(context, profiles, result)
            except RuntimeError:
                pass  # Read-only worker may finish after the window is closed.

        self._lidar_discovery_thread = Thread(
            target=probe, name="calibration-lidar-discovery", daemon=True)
        self.notice("正在后台核验激光雷达身份和IP…")
        self._lidar_discovery_thread.start()

    def _finish_lidar_discovery(self, context, profiles, result):
        self._lidar_discovery_thread = None
        if (self._shutdown or not self.session or
                context != (str(self.session.root), self._lidar_discovery_revision)):
            return
        updated = []
        for model, profile in profiles.items():
            if self.session.data["lidar"].get(model) == profile:
                self.lidar_discovered[model] = result[model]
                updated.append(model)
        if updated:
            self.refresh_tables()
            count = sum(bool(result[m].get("found")) for m in updated)
            self.notice(f"雷达自动检查完成：已发现 {count}/{len(updated)} 台")

    def cancel_job(self):
        self._handoff = None
        self._reserved_serials.clear()
        self.pending_capture = None
        if self.thread is not None:
            self.notice("正在完成当前数据写入或计算，请等待任务结束；不会强制终止写入线程")
        super().cancel_job()
        self.controls()

    def _prepare_devices(self, serials, lidar, callback):
        if self.busy or self._handoff:
            raise ValueError("请等待当前任务或设备释放完成")
        host = self.host
        if host is None:
            callback()
            return
        self._reserved_serials = set(serials)
        self._handoff = dict(deadline=time.monotonic() + 10., callback=callback)
        host._sensor_start_queue.clear()
        host._sensor_start_timer.stop()
        if getattr(host, "_pending_secondary_serial", None) in serials:
            host._pending_secondary_serial = None
        if getattr(host, "_pending_primary_serial", None) in serials:
            host._pending_primary_serial = None
        for serial in serials:
            host.stop_preview_camera(serial)
        if host.selected and host.selected["serial"] in serials:
            host.disconnect_primary_camera()
        if host.secondary_selected and host.secondary_selected["serial"] in serials:
            host.disable_dual_preview()
        if lidar:
            if hasattr(host, "stop_all_lidars"):
                host.stop_all_lidars()
            else:
                host.lidar_page.rosbag.stop_record()
                host.lidar_page.controller.stop()
        self.notice("正在交接设备，释放完成后自动继续…")
        self.controls()

        def poll():
            if self._handoff is None:
                return
            waiting = bool(set(serials) & set(host._stopping_preview_workers))
            channels = getattr(host, "lidar_pages", {"default": host.lidar_page}).values()
            waiting |= bool(lidar and any(p.controller.active or p.controller.stopping or p.rosbag.active or
                (hasattr(p, "fusion_process") and p.fusion_process.state() != QProcess.NotRunning)
                for p in channels))
            if waiting and time.monotonic() < self._handoff["deadline"]:
                QTimer.singleShot(25, poll)
                return
            job, self._handoff = self._handoff, None
            if waiting:
                self._reserved_serials.clear()
                self.notice("设备释放超时，请检查原采集任务后重试")
                self.controls()
                return
            self.action(job["callback"])
            # Worker ownership replaces handoff reservations after opening.
            if not self.busy:
                self._reserved_serials.clear()
            host.update_controls()
        QTimer.singleShot(0, poll)

    def connect_selected(self):
        self._laser_preview_mode=False
        if self.workers:
            raise ValueError("先断开当前标定相机，等待释放后再连接")
        if self.host is not None and self.host.sdk is not None:
            self.sdk = self.host.sdk
            self.devices = list(self.host.cameras)
        serials = [CAMERAS[c] for c in self.selected_cameras()]
        self._prepare_devices(serials, False, lambda: super(IntegratedCalibrationPage, self).connect_selected())

    def start_lidar(self):
        self._prepare_devices([], True, lambda: super(IntegratedCalibrationPage, self).start_lidar())

    def run_laser(self, operation, **kwargs):
        if operation == "capture":
            serial = CAMERAS[self.laser_selection()[0]]
            self._prepare_devices([serial], False,
                lambda: super(IntegratedCalibrationPage, self).run_laser(operation, **kwargs))
        else:
            super().run_laser(operation, **kwargs)

    def disconnect_camera(self):
        self._laser_preview_wanted=False
        self._pending_laser_preview_camera=None
        self.disconnect_cameras()

    def disconnect_cameras(self):
        self._handoff = None
        self._reserved_serials.clear()
        super().disconnect_cameras()
        self.controls()
        if self.host:
            self.host.update_controls()

    def stop_preview(self):
        self.disconnect_cameras()

    def finished_camera(self, camera, worker):
        super().finished_camera(camera, worker)
        if self.host:
            self.host.overview_page.clear_camera_frame(worker.serial)
            self.host.update_controls()

    def run_thread(self, function, done=None):
        # Group delete/undo, fixed validation and activation all use this route.
        # Only tiny stat signatures are observed on the GUI thread.
        from .migration import catalog_signature
        root = self.session.root if self.session else None
        before = catalog_signature(root) if root is not None else None

        def execute():
            try:
                return function()
            finally:
                if root is not None and catalog_signature(root) != before:
                    try:
                        self._catalog_requested.emit(str(root))
                    except RuntimeError:
                        pass  # The page was closed; immutable source data remain intact.
        return super().run_thread(execute, done)

    def queue_catalog_update(self, root):
        if self._shutdown:
            return
        self._catalog_pending.add(str(Path(root).resolve()))
        self._catalog_timer.start(150)

    def _start_catalog_update(self):
        if self._shutdown or not self._catalog_pending or self._catalog_thread is not None:
            return
        if self.busy or self._handoff is not None:
            self._catalog_timer.start(250)
            return
        root = sorted(self._catalog_pending)[0]
        self._catalog_pending.remove(root)
        from .migration import catalog_signature
        signature = catalog_signature(root)
        if self._catalog_signatures.get(root) == signature:
            self._catalog_timer.start(0)
            return
        self._catalog_root = root
        self._catalog_inflight_signature = signature

        def update():
            from .migration import refresh_parameter_catalog, CatalogChangedError
            error, retry = "", False
            try:
                refresh_parameter_catalog(root)
            except CatalogChangedError as exc:
                error, retry = str(exc), True
            except Exception as exc:
                error = str(exc)
            try:
                self._catalog_finished.emit(root, error, retry)
            except RuntimeError:
                pass  # Python worker has no Qt-owned thread or sensor handles.
        self._catalog_thread = Thread(target=update, name="calibration-parameter-catalog", daemon=True)
        self._catalog_thread.start()

    def _catalog_update_finished(self, root, error, retry):
        signature = self._catalog_inflight_signature
        self._catalog_thread = None
        self._catalog_root = None
        self._catalog_inflight_signature = None
        if not error:
            from .migration import catalog_signature
            if catalog_signature(root) == signature:
                self._catalog_signatures[root] = signature
            elif not self._shutdown:
                self._catalog_pending.add(root)
        elif retry and not self._shutdown:
            self._catalog_pending.add(root)
        else:
            self.log("分类参数目录未更新（历史文件保留）：" + error)
        if self._catalog_pending and not self._shutdown:
            self._catalog_timer.start(300 if retry else 0)

    def process_finished(self, code, *args):
        context = self._job_context or {}
        root = context.get("session") or (str(self.session.root) if self.session else None)
        super().process_finished(code, *args)
        self._reserved_serials.clear()
        self.sync_debug_intrinsics()
        if root and code == 0:
            self.queue_catalog_update(root)

    def shutdown(self):
        self._laser_preview_wanted=False
        self._pending_laser_preview_camera=None
        if self.has_running_processes():
            return False
        self.disconnect_cameras()
        if self.workers:
            return False
        self.timer.stop()
        self.lidar.shutdown()
        if self._session_lock:
            self._session_lock.close()
            self._session_lock = None
        self._shutdown = True
        return True
