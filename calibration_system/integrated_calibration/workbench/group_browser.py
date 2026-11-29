"""Native, session-local group previews; all large reads occur outside the GUI."""
import json
from pathlib import Path
import cv2
import numpy as np
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (QDialog,QVBoxLayout,QHBoxLayout,QTabWidget,QLabel,
    QPushButton,QPlainTextEdit,QWidget,QSplitter,QDialogButtonBox,QComboBox)
from .widgets import ImageView
from .session import CAMERAS,read_json
from .dataset import operation_lock, _checked


def load_group(session, group):
    with operation_lock(session):
        paths=[_checked(session,p) for p in group['paths']]
        images=[];meta=[];cloud=None;error='';projections=[]
        if group['kind']=='laser':
            scene=paths[0];image_paths=[scene/'image.png']
            for p in (scene/'source.json',scene/'image.json',scene/'capture_result.json'):
                if p.exists():
                    try:meta.append(dict(file=p.name,data=read_json(p)))
                    except (ValueError,OSError) as exc:error+='\n'+str(exc)
            try:
                from .cloud_compare import read_cloud
                model=group['device'].split('_')[1]
                xyz=read_cloud(session,next((scene/'pointcloud').glob('*.db3')),model)
                # Reading is full density; only the plot is bounded.
                cloud=dict(points=xyz[::max(1,len(xyz)//120000)],count=len(xyz),frame=session.data['lidar'][model]['frame'])
            except Exception as exc:error='点云查看：'+str(exc)
            for ref in reversed(session.data.get('reports',[])):
                try:
                    report=read_json(session.resolve(ref))
                    if report.get('kind')=='projection' and report.get('source',{}).get('path')==str((scene/'source.json').relative_to(session.root)):
                        for name,item in report.get('images',{}).items():
                            image=cv2.imread(str(session.resolve(item)))
                            if image is not None:projections.append((name,image))
                        break
                except (ValueError,OSError,KeyError):continue
        else:
            image_paths=[]
            for p in paths:
                if p.is_dir():image_paths.extend(sorted(p.glob('*.png')))
                elif p.suffix=='.png':image_paths.append(p)
        for p in image_paths:
            image=cv2.imread(str(p))
            if image is None:
                error+='\n无法读取图片：'+p.name;continue
            side=p.with_suffix('.json')
            try:data=read_json(side) if side.exists() else {}
            except (ValueError,OSError) as exc:data={};error+='\n'+str(exc)
            if not isinstance(data,dict):
                error+='\n元信息不是JSON对象：'+side.name;data={}
            serial=data.get('camera_serial','')
            label=next((c for c,s in CAMERAS.items() if s==serial),p.stem)
            overlay=image.copy()
            try:
                from ..camera.chessboard import find_chessboard,PATTERN
                found,corners=find_chessboard(cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)) if group['kind']!='laser' else (False,None)
                if found:cv2.drawChessboardCorners(overlay,PATTERN,corners,True)
            except Exception:pass
            images.append(dict(label=label,serial=serial,image=image,overlay=overlay))
            meta.append(dict(file=p.name,data=data))
        return dict(group=group,images=images,meta=meta,cloud=cloud,error=error,projections=projections,
                    source_paths=[str(path) for path in paths])


class GroupPreview(QDialog):
    def __init__(self,data,parent=None,delete_callback=None):
        super().__init__(parent)
        group=data['group']
        label=group.get('label',group.get('display_name',group['id']))
        source_paths=data.get('source_paths',group.get('paths',[]))
        self.setWindowTitle('采集组 · '+label)
        self.setToolTip('\n'.join(source_paths))
        self.resize(1080,740)
        self.setMinimumSize(440,350)
        layout=QVBoxLayout(self)
        info=QLabel(f"{label} · {group['status']}")
        info.setToolTip('\n'.join(source_paths))
        info.setWordWrap(True);info.setObjectName('panelHint');layout.addWidget(info)
        tabs=QTabWidget();tabs.setObjectName('workbenchTabs');layout.addWidget(tabs,1)
        page=QWidget();rows=QVBoxLayout(page);splitter=QSplitter(Qt.Horizontal)
        self.views=[]
        for item in data['images']:
            pane=QWidget();col=QVBoxLayout(pane);title=QLabel(item['label']);title.setToolTip(item['serial']);col.addWidget(title)
            view=ImageView();view.show_image(item['image']);col.addWidget(view,1);self.views.append((view,item));splitter.addWidget(pane)
        rows.addWidget(splitter,1)
        if data['group']['kind']!='laser':
            toggle=QComboBox();toggle.addItems(['原图','检测角点'])
            toggle.currentIndexChanged.connect(lambda i:[v.show_image(d['overlay'] if i else d['image']) for v,d in self.views])
            rows.addWidget(toggle)
        if not data['images']:rows.addWidget(QLabel('本组没有可读取图像，请查看元信息'))
        tabs.addTab(page,'原图 / 角点')
        if data['cloud'] is not None:
            from ..lidar.view import PointCloudView
            cloud=data['cloud'];pane=QWidget();col=QVBoxLayout(pane)
            col.addWidget(QLabel(f"完整帧 {cloud['count']:,} 点；仅绘制按比例抽样，原始文件不变"))
            view=PointCloudView();view.set_source_label('PLAYBACK',cloud['frame'])
            points=cloud['points'];view.set_points(np.column_stack((points,np.full(len(points),150))))
            col.addWidget(view,1);tabs.addTab(pane,'完整点云')
        for name,image in data['projections']:
            view=ImageView();view.show_image(image);tabs.addTab(view,{'all_returns':'全场景投影','board':'板面投影','board_zoom':'板面放大'}.get(name,name))
        detail=QPlainTextEdit();detail.setReadOnly(True)
        detail.setPlainText(json.dumps(dict(group=data['group'],metadata=data['meta'],error=data['error']),ensure_ascii=False,indent=2))
        tabs.addTab(detail,'元信息')
        if data['error']:
            error=QLabel(data['error']);error.setWordWrap(True);layout.addWidget(error)
        buttons=QDialogButtonBox(QDialogButtonBox.Close);buttons.rejected.connect(self.reject)
        if delete_callback:
            delete=QPushButton('删除本组');delete.setToolTip('移至会话回收区，可撤销')
            buttons.addButton(delete,QDialogButtonBox.ActionRole)
            delete.clicked.connect(lambda: (self.accept(),delete_callback(data['group'])))
        layout.addWidget(buttons)
