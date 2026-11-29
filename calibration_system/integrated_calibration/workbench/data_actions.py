"""Small native UI actions for reversible calibration-group management."""
import json
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QDialog,QVBoxLayout,QPlainTextEdit,QDialogButtonBox,QMessageBox,QTabWidget,QWidget,QLabel,QTableWidget,QTableWidgetItem,QHeaderView
from .dataset import groups,remove_group,restore_group,toggle_group
from .session import CAMERAS,read_json


class DataActions:
    def refresh_visual_groups(self):
        from .window import row_values
        if not hasattr(self,'visual_data_table') or not self.session:return
        cameras=self.selected_cameras();kind='edges' if len(cameras)==2 else 'intrinsics';device='_'.join(cameras)
        old_id=(self.visual_groups[self.visual_data_table.currentRow()]['id'],self.visual_groups[self.visual_data_table.currentRow()]['role']) if self.visual_groups and 0<=self.visual_data_table.currentRow()<len(self.visual_groups) else None
        self.visual_groups=groups(self.session,kind,device)
        row_values(self.visual_data_table,[[('测试' if g['role']=='validation' else '训练'),g.get('label',g['id']),
                    ('已排除 · ' if g['excluded'] else '')+g['status']] for g in self.visual_groups])
        for row,group in enumerate(self.visual_groups):
            self.visual_data_table.item(row,1).setToolTip('\n'.join(str(self.session.root/p) for p in group['paths']))
        old_id=getattr(self,"_visual_select_id",None) or old_id
        self._visual_select_id=None
        if getattr(self,"_visual_select_latest",False) and self.visual_groups:
            self._visual_select_latest=False
            newest=max(self.visual_groups,key=lambda g:max((self.session.root/p).stat().st_mtime_ns for p in g['paths']))
            old_id=(newest['id'],newest['role'])
        if old_id:
            index=next((i for i,g in enumerate(self.visual_groups) if (g['id'],g['role'])==old_id),None)
            if index is not None:self.visual_data_table.selectRow(index)
        counts={role:sum(g['role']==role and g['status']=='完整' and not g['excluded'] for g in self.visual_groups) for role in ('train','validation')}
        minimum=(6,2) if kind=='edges' else (12,4)
        self.visual_count.setText(f"{device} · 有效训练 {counts['train']}/{minimum[0]} · 独立验证 {counts['validation']}/{minimum[1]} · 双击查看，删除可撤销")

    def visual_group(self):
        i=self.visual_data_table.currentRow()
        if not 0<=i<len(self.visual_groups):raise ValueError('请先选择一组数据')
        return self.visual_groups[i]

    def scene_group(self):
        camera,model,_=self.laser_selection();scene=self.selected_scene()
        return next(g for g in groups(self.session,'laser',f'{camera}_{model}') if g['id']==scene.name and g['role']==scene.parent.name)

    def preview_group(self,group):
        from .group_browser import load_group,GroupPreview
        session=self.session
        def show(data):
            self.group_dialog=GroupPreview(data,self,lambda g:self.action(lambda:self.delete_preview_group(g,session.root)))
            self.group_dialog.show()
        self.run_thread(lambda:load_group(session,group),show)

    def delete_preview_group(self,group,root):
        if self.session is None or self.session.root!=root:
            self.notice("会话已经切换，旧预览不能删除当前会话的数据")
            return
        self.delete_group(group)

    def preview_visual_group(self):self.preview_group(self.visual_group())
    def preview_scene(self):self.preview_group(self.scene_group())

    def preview_latest_visual(self):
        self.refresh_visual_groups()
        if not self.visual_groups:raise ValueError('当前任务尚无采集数据')
        # Diagnostics and normal captures both participate in the chronological view.
        latest=max(range(len(self.visual_groups)),key=lambda i:max((self.session.root/p).stat().st_mtime_ns for p in self.visual_groups[i]['paths']))
        self.visual_data_table.selectRow(latest);self.preview_visual_group()

    def preview_latest_scene(self):
        self.refresh_scenes()
        if not self.scene_paths:raise ValueError('当前组合尚无采集数据')
        def captured_at(scene):
            source=scene/'source.json'
            return (source if source.is_file() else scene).stat().st_mtime_ns
        latest=max(range(len(self.scene_paths)),key=lambda i:captured_at(self.scene_paths[i]))
        self.scenes_table.selectRow(latest);self.preview_scene()

    def mutate_group(self,operation,group=None):
        session=self.session
        def run():return operation(session,group) if group is not None else operation(session)
        def done(result):
            self.notice('数据操作完成；删除可撤销，历史结果保留，当前验收状态将重新检查')
            self.log(json.dumps(result,ensure_ascii=False,default=str))
        self.run_thread(run,done)

    def delete_group(self,group):self.mutate_group(remove_group,group)
    def delete_visual_group(self):self.delete_group(self.visual_group())
    def delete_scene(self):self.delete_group(self.scene_group())
    def undo_group_delete(self):self.mutate_group(restore_group)
    def toggle_visual_group(self):self.mutate_group(toggle_group,self.visual_group())

    def refresh_scene_counts(self):
        if not self.session:return
        camera,model,_=self.laser_selection();items=groups(self.session,'laser',f'{camera}_{model}')
        valid={role:0 for role in ('train','validation')};pending=excluded=0
        for item in items:
            if item['excluded']:excluded+=1
            elif self.board_status(self.session.root/item['paths'][0])=='已确认':valid[item['role']]+=1
            else:pending+=1
        self.scene_count.setText(f"已确认训练 {valid['train']}/6 · 独立测试 {valid['validation']}/2 · 待处理 {pending} · 已排除 {excluded}")

    def refresh_laser_versions(self):
        if not self.session or not hasattr(self,'laser_version'):return
        camera,model,kind=self.laser_selection();previous=self.laser_version.currentData()
        versions=self.session.data.get('laser_edges',{}).get(f'{camera}_{model}',{}).get('versions',[])
        self.laser_version.blockSignals(True);self.laser_version.clear()
        for item in reversed(versions):
            self.laser_version.addItem(item['version'],item['version'])
            self.laser_version.setItemData(self.laser_version.count()-1,f"{camera} / {CAMERAS[camera]} · {model}\n{item.get('qa_status','候选，待验证')}",Qt.ToolTipRole)
        if model in self.session.data.get('laser',{}) or model in self.session.data.get('laser_active',{}):
            self.laser_version.addItem('当前系统外参（历史主结果保留）','__active__')
        if self.laser_version.count()==0:self.laser_version.addItem('尚无候选，请采集并求解',None)
        if getattr(self,'_select_latest_candidate',False) and versions:
            previous=versions[-1]['version'];self._select_latest_candidate=False
        index=self.laser_version.findData(previous)
        if index>=0:self.laser_version.setCurrentIndex(index)
        self.laser_version.setEnabled(kind=='primary' and self.laser_version.count()>0)
        self.laser_diagnostic.setEnabled(kind=='primary')
        self.laser_version.blockSignals(False)
        self.refresh_laser_context()

    def show_laser_result(self):
        from .laser_registry import get_candidate,active_entry,qa
        camera,model,kind=self.laser_selection();version=self.laser_version.currentData()
        if kind=='primary' and version and version!='__active__':
            entry=get_candidate(self.session,camera,model,version);state=qa(self.session,camera,model,version)
        else:
            entry=active_entry(self.session,model);state={'status':'历史/当前激活结果，几何可用性需通过版本检查'}
        value=read_json(self.session.resolve(entry['result']))
        matrix_camera=entry.get('camera',camera)
        display_transform=value.get('T_camera_from_lidar')
        composition=None
        if kind!='primary' or version=='__active__':
            from .laser_registry import effective_active
            try:
                composition=effective_active(self.session,camera,model)
                display_transform=composition['T_camera_from_lidar'];matrix_camera=camera
            except (ValueError,OSError,KeyError) as exc:
                state={'status':'历史局部矩阵；当前所选相机的有效外参不可用：'+str(exc)}
        validation=None
        for ref in reversed(self.session.data.get('reports',[])):
            report=read_json(self.session.resolve(ref))
            if (report.get('status')=='FIXED_TRANSFORM_VALIDATION' and report.get('lidar_id')==model
                    and report.get('validation_inputs',{}).get('camera')==camera
                    and report['validation_inputs'].get('primary')==entry['result']):
                validation=report;break
        self.open_result_dialog(dict(selected_camera=camera,selected_lidar=model,entry=entry,quality=state,result=value,latest_validation=validation,
                                     matrix_camera=matrix_camera,display_transform=display_transform,composition=composition))

    def open_result_dialog(self,value):
        dialog=QDialog(self);dialog.setWindowTitle('标定结果 · 矩阵与验证');dialog.resize(920,720)
        layout=QVBoxLayout(dialog)
        heading=QLabel(f"{value.get('selected_camera','')} / {value.get('selected_lidar','')} · {value.get('entry',{}).get('version','历史主结果')}")
        heading.setObjectName('sectionTitle');heading.setWordWrap(True);layout.addWidget(heading)
        tabs=QTabWidget();tabs.setObjectName('workbenchTabs');layout.addWidget(tabs,1)
        overview=QWidget();column=QVBoxLayout(overview)
        quality=value.get('quality',{})
        label=QLabel({'validated':'独立测试数值通过，仍待人工验收','pending_or_failed':'待验证或验证未通过','stale':'数据或输入变化，需要重新检查'}.get(quality.get('status'),quality.get('status','待验收')))
        label.setWordWrap(True);column.addWidget(label)
        result=value.get('result',{})
        target=value.get('matrix_camera',value.get('selected_camera','camera'))
        equation=QLabel(f'矩阵目标：{target}_optical_frame；方向：p_{target} = T_{target}_from_lidar × p_lidar；平移单位：米')
        equation.setWordWrap(True);column.addWidget(equation)
        matrix=value.get('display_transform',result.get('T_camera_from_lidar'))
        matrix_text=QPlainTextEdit();matrix_text.setReadOnly(True);matrix_text.setMaximumHeight(140)
        if matrix:
            matrix_text.setPlainText('\n'.join('[ '+'  '.join(f'{v: .7f}' for v in row)+' ]' for row in matrix))
        else:matrix_text.setPlainText('此记录没有直接相机—雷达矩阵，请查看完整来源')
        column.addWidget(matrix_text)
        validation=value.get('latest_validation') or result
        records=validation.get('per_scene_metrics',[])
        metric_camera=validation.get('validation_inputs',{}).get('camera') or next((c for c,s in CAMERAS.items() if s==result.get('camera_serial')),value.get('entry',{}).get('camera','未知'))
        metric_hint=QLabel(f'指标来源：{metric_camera}；历史训练 / 留出数据，不等于当前所选相机的新采集验收。' if records else '暂无此版本可显示的验证指标')
        metric_hint.setWordWrap(True);metric_hint.setObjectName('panelHint');column.addWidget(metric_hint)
        metrics=QTableWidget(0,4);metrics.setHorizontalHeaderLabels(['场景 / 组号','用途','RMS (mm)','RMS (px)'])
        metrics.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        metrics.setEditTriggers(QTableWidget.NoEditTriggers);metrics.setAlternatingRowColors(True)
        metrics.setRowCount(len(records))
        for i,record in enumerate(records):
            for j,item in enumerate((record.get('scene',record.get('index','')), '独立测试' if record.get('role')=='validation' else '训练',
                                      f"{record.get('rms_mm',0):.2f}",f"{record.get('rms_px',0):.2f}")):
                metrics.setItem(i,j,QTableWidgetItem(str(item)))
        column.addWidget(metrics,1);tabs.addTab(overview,'矩阵与验证')
        text=QPlainTextEdit();text.setReadOnly(True)
        text.setPlainText(json.dumps(value,ensure_ascii=False,indent=2,default=str));tabs.addTab(text,'完整结果与来源')
        buttons=QDialogButtonBox(QDialogButtonBox.Close);buttons.rejected.connect(dialog.reject);layout.addWidget(buttons)
        self.result_dialog=dialog;dialog.show()

    def activate_laser_candidate(self):
        from .laser_registry import activate,get_candidate,active_entry
        camera,model,kind=self.laser_selection()
        if kind!='primary':raise ValueError('检查模式不激活结果；请切换独立标定并选择候选版本')
        version=self.laser_version.currentData()
        if not version or version=='__active__':raise ValueError('请先选择一条新候选结果；当前系统外参已保留，无需重复激活')
        entry=get_candidate(self.session,camera,model,version)
        try:
            previous=active_entry(self.session,model)
            old=f"{previous['camera']} / {previous.get('version','历史版本')}"
        except ValueError:old='无'
        diagnostic=self.laser_diagnostic.isChecked()
        answer=QMessageBox.question(self,'启用所选雷达外参',f"{model} 当前来源：{old}\n新来源：{camera} / {entry['version']}\n{'允许未通过门槛的诊断使用，验证结论不会改变。' if diagnostic else '仅允许独立验证通过的候选。'}\n原版本保留，是否切换？")
        if answer!=QMessageBox.Yes:return
        session=self.session
        self.run_thread(lambda:activate(session,camera,model,version,allow_diagnostic=diagnostic),
                        lambda _:self.notice('已切换当前雷达外参；旧结果保留'))
