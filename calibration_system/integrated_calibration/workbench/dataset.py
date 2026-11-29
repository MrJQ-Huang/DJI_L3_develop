"""Session-local data groups, reversible removal and cross-process mutation locks."""
from contextlib import contextmanager
from functools import wraps
import fcntl
import json
import os
from pathlib import Path
import threading
import uuid

from .session import CAMERAS, EDGES, atomic_json, read_json, stamp
from .names import visual_files, parse_visual, visual_filename, group_index, group_id, selection_path, display_name, check_visual_context

_LOCKS = {}
_LOCKS_GUARD = threading.Lock()
_LOCAL = threading.local()


@contextmanager
def operation_lock(session):
    """Nonblocking, reentrant within a thread; shared by CLI and GUI jobs."""
    key = (os.getpid(), str(session.root.resolve()))
    with _LOCKS_GUARD:
        lock = _LOCKS.setdefault(key, threading.RLock())
    if not lock.acquire(blocking=False):
        raise ValueError("该会话正在采集、求解或管理数据，请等待任务完成")
    held = getattr(_LOCAL, 'held', {})
    _LOCAL.held = held
    stream = None
    try:
        if key not in held:
            stream = (session.root / '.dataset.lock').open('a')
            try:
                fcntl.flock(stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise ValueError("该会话正被其他进程使用，请等待任务完成")
        held[key] = held.get(key, 0) + 1
        try:
            yield
        finally:
            held[key] -= 1
            if not held[key]:
                del held[key]
    finally:
        if stream is not None:
            stream.close()
        lock.release()


def locked(function):
    @wraps(function)
    def call(session, *args, **kwargs):
        with operation_lock(session):
            return function(session, *args, **kwargs)
    return call


def _read(path, default=None):
    if not path.exists():
        return {} if default is None else default
    try:
        value=read_json(path)
    except (OSError, ValueError, TypeError) as exc:
        raise ValueError(f"元信息损坏，请保留原文件并检查：{path.name}：{exc}") from exc
    if not isinstance(value,dict):
        raise ValueError(f"元信息应为JSON对象：{path.name}")
    return value


def _display_read(path):
    try:return _read(path)
    except ValueError as exc:return {'_error':str(exc)}


def _validate(kind, device, role=None):
    if kind == 'intrinsics':
        valid = device in CAMERAS
    elif kind == 'edges':
        valid = device in {f'{a}_{b}' for a,b in EDGES}
    elif kind == 'laser':
        valid = device in {f'{c}_{m}' for c in CAMERAS for m in ('AT128','QT128')}
    else:
        valid = False
    if not valid or role not in (None, 'train', 'validation'):
        raise ValueError('无效的数据任务或用途')


def dataset_revision(session, kind, device, role=None):
    _validate(kind, device, role)
    revisions = _read(session.root / '.dataset_revisions.json')
    if role is None:
        return {r: revisions.get(f'{kind}/{device}/{r}', 0) for r in ('train','validation')}
    return revisions.get(f'{kind}/{device}/{role}', 0)


@locked
def touch_dataset(session, kind, device, role):
    _validate(kind, device, role)
    path = session.root / '.dataset_revisions.json'
    revisions = _read(path)
    key = f'{kind}/{device}/{role}'
    revisions[key] = revisions.get(key, 0) + 1
    atomic_json(path, revisions)


def dataset_fingerprint(session, kind, device, role=None):
    """Lightweight file inventory, NOT a replacement for input SHA-256 validation."""
    _validate(kind, device, role)
    result = []
    for r in (('train','validation') if role is None else (role,)):
        base = session.root / kind / device / r
        if not base.exists():
            continue
        for p in sorted(base.rglob('*')):
            if p.is_file() and p.suffix in ('.png','.json','.db3','.yaml'):
                st = p.stat()
                result.append((str(p.relative_to(session.root)), st.st_size, st.st_mtime_ns))
    return result


def _checked(session, relative):
    path = session.root / relative
    root = session.root.resolve()
    if path.is_symlink() or not path.resolve().is_relative_to(root):
        raise ValueError('数据路径越出当前会话或为符号链接')
    for part in path.relative_to(session.root).parents:
        if (session.root / part).is_symlink():
            raise ValueError('数据路径包含符号链接')
    return path


def _reserved_ids(session, kind, device, role):
    base = session.root / kind / device / role
    if kind == 'laser':
        identifiers = {p.name for p in base.glob('scene_*') if p.is_dir()}
    else:
        identifiers = {group_id(p) for p in visual_files(base)}
    for path in (session.root/'.recycle').glob('*/manifest.json'):
        group = _read(path).get('group', {})
        if (group.get('kind'),group.get('device'),group.get('role')) == (kind,device,role) and not group.get('diagnostic'):
            identifiers.add(group['id'])
    return identifiers


def _indices(session, kind, device, role):
    ids = _reserved_ids(session, kind, device, role)
    legacy = sorted(name for name in ids if group_index(name) is None)
    return {name:group_index(name) if group_index(name) is not None else legacy.index(name)+1 for name in ids}


def groups(session, kind, device, *, diagnostics=True):
    _validate(kind, device)
    result = []
    for role in ('train','validation'):
        base = session.root / kind / device / role
        if kind == 'laser':
            for scene in sorted(base.glob('scene_*')):
                if not scene.is_dir():continue
                capture = _display_read(scene / 'capture_result.json')
                selection = _display_read(scene/'selection.json')
                excluded = bool(selection.get('excluded'))
                result.append(dict(id=scene.name, kind=kind, device=device, role=role,
                    paths=[str(scene.relative_to(session.root))], excluded=excluded,
                    status='完整' if capture.get('status')=='CAPTURE_OK_NOT_CALIBRATED' else '采集未完成',
                    error=capture.get('error',capture.get('_error',selection.get('_error','')))))
        else:
            collected = {}
            for path in visual_files(base):
                collected.setdefault(group_id(path), []).append(path)
            cameras = device.split('_') if kind == 'edges' else [device]
            for name, present in sorted(collected.items(),key=lambda item:(group_index(item[0]) or 0,item[0])):
                parsed = parse_visual(present[0])
                expected = []
                for camera in cameras:
                    parent = base / CAMERAS[camera] if kind == 'edges' else base
                    for suffix in ('.png','.json'):
                        filename = name+suffix if parsed['legacy'] else visual_filename(kind,device,role,parsed['index'],camera,suffix)
                        expected.append(parent / filename)
                paths = sorted(set(present) | {p for p in expected if p.is_file()})
                selection=_display_read(base/'.selections'/f'{name}.json')
                excluded = bool(selection.get('excluded'))
                errors=[d['_error'] for d in [_display_read(p) for p in paths if p.suffix=='.json'] if '_error' in d]
                if selection.get('_error'):errors.append(selection['_error'])
                complete = set(paths)==set(expected)
                result.append(dict(id=name,kind=kind,device=device,role=role,
                    paths=[str(p.relative_to(session.root)) for p in paths],excluded=excluded,
                    status=('元信息异常' if errors else '完整') if complete else '文件不完整',error='; '.join(errors)))
    if diagnostics and kind in ('intrinsics','edges'):
        wanted = set(device.split('_'))
        for folder in sorted((session.root/'diagnostics/chessboard').glob('*')):
            metadata = [_display_read(p) for p in folder.glob('*.json')]
            if {d.get('camera_position') for d in metadata} != wanted:
                continue
            result.append(dict(id=folder.name,kind=kind,device=device,
                role=metadata[0].get('role','train'),paths=[str(folder.relative_to(session.root))],
                excluded=True,status='棋盘未检出',error='不计入标定集',diagnostic=True))
    indices = {role:_indices(session,kind,device,role) for role in ('train','validation')}
    for group in result:
        index = indices[group['role']].get(group['id']) or group_index(group['id']) or 1
        label = display_name(kind,device,group['role'],index)
        if group.get('diagnostic'):label += '（未检出）'
        group.update(index=index,label=label,display_name=label)
    return result


def effective_files(session, folder):
    """Selection-aware vision solver input paths (also used for count/QA)."""
    folder = Path(folder)
    try:
        parts=folder.relative_to(session.root).parts
    except ValueError:
        parts=()
    context = dict(kind=parts[0],device=parts[1],role=parts[2]) if len(parts)>=3 and parts[0] in ('intrinsics','edges') else {}
    for path in visual_files(folder):
        if _read(selection_path(folder,path)).get('excluded'):continue
        camera=next((c for c,s in CAMERAS.items() if path.parent.name==s),None)
        if context.get('kind')=='intrinsics':camera=context['device']
        check_visual_context(path,camera=camera,**context)
        yield path


def next_group_index(session, kind, device, role):
    """New names, old names and recycled identifiers share one numeric space."""
    _validate(kind,device,role)
    values = _indices(session,kind,device,role)
    return max(values.values(),default=0)+1


def _current_group(session, group):
    for item in groups(session,group['kind'],group['device']):
        if (item['id'],item['role'])==(group['id'],group['role']):return item
    raise ValueError('所选组已变化，请刷新后重试')


@locked
def remove_group(session, group):
    group = _current_group(session,group)
    token = stamp()+'_'+uuid.uuid4().hex[:8]
    box = session.root/'.recycle'/token
    box.mkdir(parents=True)
    paths = list(group['paths'])
    if group['kind']!='laser' and not group.get('diagnostic'):
        select = session.root/group['kind']/group['device']/group['role']/'.selections'/(group['id']+'.json')
        if select.exists():paths.append(str(select.relative_to(session.root)))
    for relative in paths:
        source = _checked(session,relative)
        if not source.exists():raise ValueError('所选数据已不存在')
    manifest = dict(schema=1,group=group,paths=paths,phase='moving',created=stamp())
    atomic_json(box/'manifest.json',manifest)
    moved=[]
    try:
        for relative in paths:
            source=_checked(session,relative);target=box/'payload'/relative
            target.parent.mkdir(parents=True,exist_ok=True)
            os.replace(source,target);moved.append(relative)
        touch_dataset(session,group['kind'],group['device'],group['role'])
        manifest['phase']='deleted';atomic_json(box/'manifest.json',manifest)
    except BaseException:
        for relative in reversed(moved):
            source=box/'payload'/relative;target=_checked(session,relative)
            target.parent.mkdir(parents=True,exist_ok=True);os.replace(source,target)
        manifest['phase']='rolled_back';atomic_json(box/'manifest.json',manifest)
        raise
    return dict(token=token,group=group)


@locked
def restore_group(session, token=None):
    manifests=sorted((session.root/'.recycle').glob('*/manifest.json'),reverse=True)
    chosen=next((p for p in manifests if (token is None or p.parent.name==token) and _read(p).get('phase')=='deleted'),None)
    if chosen is None:raise ValueError('没有可撤销的删除')
    data=_read(chosen);box=chosen.parent
    for relative in data['paths']:
        if _checked(session,relative).exists():raise ValueError('原位置已存在文件，无法覆盖恢复')
        if not (box/'payload'/relative).exists():raise ValueError('回收数据不完整，恢复已停止')
    data['phase']='restoring';atomic_json(chosen,data);moved=[]
    try:
        for relative in data['paths']:
            source=box/'payload'/relative;target=_checked(session,relative)
            target.parent.mkdir(parents=True,exist_ok=True);os.replace(source,target);moved.append(relative)
        group=data['group'];touch_dataset(session,group['kind'],group['device'],group['role'])
        data['phase']='restored';data['restored']=stamp();atomic_json(chosen,data)
    except BaseException:
        for relative in reversed(moved):
            source=_checked(session,relative);target=box/'payload'/relative
            target.parent.mkdir(parents=True,exist_ok=True);os.replace(source,target)
        data['phase']='deleted';atomic_json(chosen,data)
        raise
    return data['group']


@locked
def toggle_group(session, group):
    group=_current_group(session,group)
    if group.get('diagnostic'):raise ValueError('检测失败原图只能查看或删除，不能直接恢复为有效标定组')
    if group['kind']=='laser':path=session.root/group['paths'][0]/'selection.json'
    else:path=session.root/group['kind']/group['device']/group['role']/'.selections'/(group['id']+'.json')
    old=_read(path);value=dict(excluded=not old.get('excluded',False),reason='界面手动排除',updated=stamp(),previous=old)
    atomic_json(path,value);touch_dataset(session,group['kind'],group['device'],group['role'])
    return value


@locked
def bind_result_dataset(session, record, kind, device):
    path=session.root/'.dataset_result_versions.json'
    values=_read(path)
    values[record['sha256']]=dict(kind=kind,device=device,training_revision=dataset_revision(session,kind,device,'train'))
    atomic_json(path,values)


def result_dataset_current(session, record):
    item=_read(session.root/'.dataset_result_versions.json').get(record.get('sha256'))
    if item:
        return item['training_revision']==dataset_revision(session,item['kind'],item['device'],'train')
    parts=Path(record.get('path','')).parts
    if len(parts)>2 and parts[0]=='results' and parts[1] in ('intrinsics','stereo'):
        kind='intrinsics' if parts[1]=='intrinsics' else 'edges'
        return dataset_revision(session,kind,parts[2],'train')==0
    return True


@locked
def recover_transactions(session):
    """Roll interrupted moves back; never overwrite an existing user file."""
    recovered=[]
    for manifest in sorted((session.root/'.recycle').glob('*/manifest.json')):
        data=_read(manifest)
        if data.get('phase') not in ('moving','restoring'):continue
        box=manifest.parent;paths=data['paths']
        for relative in paths:
            original=_checked(session,relative);recycled=box/'payload'/relative
            if original.exists() and recycled.exists():raise ValueError('数据恢复冲突，请保留回收区并检查：'+relative)
            if not original.exists() and not recycled.exists():raise ValueError('数据恢复发现文件缺失：'+relative)
        if data['phase']=='moving':
            for relative in paths:
                original=_checked(session,relative);recycled=box/'payload'/relative
                if recycled.exists():
                    original.parent.mkdir(parents=True,exist_ok=True);os.replace(recycled,original)
            data['phase']='rolled_back'
        else:
            for relative in paths:
                original=_checked(session,relative);recycled=box/'payload'/relative
                if original.exists():
                    recycled.parent.mkdir(parents=True,exist_ok=True);os.replace(original,recycled)
            data['phase']='deleted'
        atomic_json(manifest,data);recovered.append(manifest.parent.name)
    return recovered
