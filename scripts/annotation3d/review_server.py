#!/usr/bin/env python3
"""Local, bounded SUSTechPOINTS review server; input immutable, output separate.

No upstream Python imports, ML libraries, native inference or external requests.
Saving drafts never manufactures a human-review receipt or full-scene 3D truth.
"""
import argparse
from collections import Counter
from datetime import datetime, timezone
import fcntl
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import mimetypes
import os
from pathlib import Path
import re
import secrets
import shutil
import subprocess
import tempfile
import threading
import time
from urllib.parse import parse_qs, unquote, urlsplit

ROOT = Path(__file__).resolve().parents[2]
TOOL = ROOT / 'data/annotation3d/tools/SUSTechPOINTS'
DEPLOY = ROOT / 'deploy/annotation3d'
COMMIT = '50fa18871a6d46507ff9057175669235885f79f9'
SCOPE = 'cam1_front_person_car'
REVIEW_SCHEMA = 'agps-annotation3d-reviews-v1'
SCENE_LABELS = {
    'walking_historical_adjustment': '历史步行 · 调整段',
    'walking_historical_embargo': '历史步行 · 隔离段',
    'walking_historical_holdout': '历史步行 · 保留评估段',
    'camera_absence_review_review_only': '前视缺人记录 · 仅供复核',
    'trial_review_only': '前向试用记录 · 仅供复核',
}
MAX_JSON = 8 * 1024**2
MAX_ASSET = 256 * 1024**2
MAX_BOXES = 2048
MAX_BATCH = 64
NAME = re.compile(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,127}\Z')


def name(value):
    if not isinstance(value, str) or not NAME.fullmatch(value) or value in ('.', '..'):
        raise ValueError('invalid scene/frame/camera identifier')
    return value


def stamp():
    return datetime.now(timezone.utc).isoformat().replace('+00:00', 'Z')


def encoded(value):
    return (json.dumps(value, ensure_ascii=False, sort_keys=True, indent=2, allow_nan=False) + '\n').encode()


def sha(data):
    return hashlib.sha256(data).hexdigest()


def file_sha(path):
    if path.stat().st_size > MAX_ASSET:
        raise ValueError('source asset exceeds 256 MiB budget')
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def no_duplicates(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError('duplicate JSON key')
        result[key] = value
    return result


def parse(data):
    if len(data) > MAX_JSON:
        raise ValueError('JSON exceeds 8 MiB budget')
    return json.loads(data, object_pairs_hook=no_duplicates,
                      parse_constant=lambda value: (_ for _ in ()).throw(ValueError('nonfinite JSON')))


def read_json(path):
    with path.open('rb') as stream:
        return parse(stream.read(MAX_JSON + 1))


def atomic(path, data, root):
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.resolve().is_relative_to(root) or path.is_symlink():
        raise ValueError('output path redirected outside review output')
    fd, temporary = tempfile.mkstemp(prefix='.review-', dir=path.parent)
    try:
        with os.fdopen(fd, 'wb') as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        Path(temporary).unlink(missing_ok=True)


def labels(value):
    if not isinstance(value, list) or len(value) > MAX_BOXES:
        raise ValueError('expected a PSR array with at most 2048 boxes')
    result = []
    for box in value:
        if not isinstance(box, dict) or not isinstance(box.get('psr'), dict):
            raise ValueError('PSR object required')
        psr = {}
        for field in ('position', 'scale', 'rotation'):
            vector = box['psr'].get(field)
            if not isinstance(vector, dict) or set(vector) != {'x', 'y', 'z'}:
                raise ValueError('PSR vectors must contain exactly x/y/z')
            if any(type(v) not in (int, float) or not math.isfinite(v) or abs(v) > 1e6 for v in vector.values()):
                raise ValueError('finite bounded PSR values required')
            if field == 'scale' and any(v <= 0 for v in vector.values()):
                raise ValueError('positive box dimensions required')
            psr[field] = dict(vector)
        category, identity = box.get('obj_type'), box.get('obj_id')
        if not isinstance(category, str) or not re.fullmatch(r'[A-Za-z][A-Za-z0-9_-]{0,63}', category):
            raise ValueError('invalid object category')
        if not isinstance(identity, str) or not re.fullmatch(r'[A-Za-z0-9_.:-]{0,128}', identity):
            raise ValueError('obj_id must be a short string')
        item = dict(psr=psr, obj_type=category, obj_id=identity)
        if 'obj_attr' in box:
            if not isinstance(box['obj_attr'], str) or len(box['obj_attr']) > 512:
                raise ValueError('invalid object attributes')
            item['obj_attr'] = box['obj_attr']
        # annotator/follows/confidence/human_verified are not review authority.
        result.append(item)
    return result


def verify_tool(tool=TOOL):
    head = subprocess.check_output(['git', '-C', str(tool), 'rev-parse', 'HEAD'], text=True).strip()
    if head != COMMIT:
        raise ValueError('upstream tool commit differs from deployment pin')
    subprocess.run(['git', '-C', str(tool), 'diff', '--quiet', 'HEAD', '--'], check=True)
    for relative in ('index.html', 'LICENSE', 'public/js/main.js', 'public/js/lib/ml/tf.min.js'):
        if not (tool / relative).is_file():
            raise ValueError('missing pinned front-end asset: ' + relative)
    return dict(repository='https://github.com/naurril/SUSTechPOINTS', commit=head,
                license_sha256=file_sha(tool / 'LICENSE'), python_dependencies=[])


class ReviewStore:
    def __init__(self, scene_root, output, *, repo=ROOT, reviews_file=None):
        self.repo = Path(repo).resolve()
        self.scene_root, self.output = Path(scene_root).resolve(), Path(output).resolve()
        allowed = self.repo / 'data/annotation3d'
        if not self.scene_root.is_dir() or not self.scene_root.is_relative_to(allowed):
            raise ValueError('scene root must be an exported directory under data/annotation3d')
        review_run = self.output.is_relative_to(allowed / 'reviews') and self.output != allowed / 'reviews'
        session_edited = (self.output.name == 'edited' and self.output.parent.name == 'annotations'
                          and self.output.parent.parent.parent == allowed / 'sessions')
        if (not (review_run or session_edited) or self.output.is_relative_to(self.scene_root)
                or self.scene_root.is_relative_to(self.output)):
            raise ValueError('separate reviews/<run> or sessions/<session>/annotations/edited output required')
        self.output.mkdir(parents=True, exist_ok=True)
        self.owner = (self.output / '.review-tool.lock').open('a+b')
        try:
            fcntl.flock(self.owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self._initialize(reviews_file)
        except Exception:
            self.close()
            raise

    def _initialize(self, reviews_file):
        allowed = self.repo / 'data/annotation3d'
        self.lock = threading.RLock()
        self.scenes = self._inventory()
        session = dict(schema='agps-annotation3d-review-session-v1',
                       scene_root=str(self.scene_root.relative_to(self.repo)), upstream_commit=COMMIT)
        session_file = self.output / 'review-session.json'
        if session_file.exists() and read_json(session_file) != session:
            raise ValueError('review output belongs to another scene root or tool version')
        atomic(session_file, encoded(session), self.output)
        self.ledger_file = Path(reviews_file).absolute() if reviews_file else self.output / 'reviews.json'
        if (self.ledger_file.name != 'reviews.json' or self.ledger_file.is_symlink()
                or not self.ledger_file.resolve().is_relative_to(allowed)
                or self.ledger_file.resolve().is_relative_to(self.scene_root)
                or self.ledger_file.resolve().is_relative_to(allowed / 'tools')):
            raise ValueError('reviews.json must be a separate annotation3d output, outside scenes/tools')
        self.ledger_root = self.ledger_file.parent.resolve()
        self.ledger_root.mkdir(parents=True, exist_ok=True)
        self.ledger_owner = (self.ledger_root / '.reviews-ledger.lock').open('a+b')
        fcntl.flock(self.ledger_owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if self.ledger_file.exists():
            ledger = read_json(self.ledger_file)
            if (ledger.get('schema') != REVIEW_SCHEMA or not isinstance(ledger.get('frames'), dict)
                    or ledger.get('output_root') != str(self.output.relative_to(self.repo))
                    or ledger.get('scene_root') != str(self.scene_root.relative_to(self.repo))):
                raise ValueError('invalid existing review ledger')
            self.reviews = ledger['frames']
        else:
            self.reviews = {}
            self._ledger()

    def close(self):
        if hasattr(self, 'ledger_owner'):
            self.ledger_owner.close()
        self.owner.close()

    def _input(self, path):
        if not path.resolve().is_relative_to(self.repo) or not path.is_file():
            raise ValueError('source is missing or escapes repository')
        return path

    def _inventory(self):
        scenes = {}
        for folder in sorted(self.scene_root.iterdir()):
            if not folder.is_dir() or (folder / 'disable').exists() or not (folder / 'lidar').is_dir():
                continue
            scene = name(folder.name)
            frames = {}
            for path in sorted((folder / 'lidar').iterdir()):
                if path.suffix not in ('.pcd', '.bin') or not path.is_file():
                    continue
                frame = name(path.stem)
                if frame in frames:
                    raise ValueError('duplicate lidar frame name')
                self._input(path)
                if path.stat().st_size > MAX_ASSET or (path.suffix == '.bin' and path.stat().st_size % 16):
                    raise ValueError('invalid point-cloud size; .bin requires float32 Nx4 XYZI')
                frames[frame] = path
            if not frames or len(frames) > 50000 or len({p.suffix for p in frames.values()}) != 1:
                raise ValueError('scene requires 1..50000 frames and one lidar extension')
            cameras, extensions, calibration, calibration_versions = {}, set(), {}, {}
            camera_root = folder / 'camera'
            if camera_root.is_dir():
                for camera in sorted(camera_root.iterdir()):
                    if not camera.is_dir():
                        continue
                    camera_name = name(camera.name)
                    images = {name(p.stem): self._input(p) for p in camera.iterdir()
                              if p.suffix.lower() in ('.jpg', '.png') and p.stem in frames}
                    extensions.update(p.suffix for p in images.values())
                    if set(images) != set(frames):
                        raise ValueError('every declared camera must have an image for every lidar frame')
                    cameras[camera_name] = images
                    path = folder / 'calib/camera' / (camera_name + '.json')
                    if path.exists():
                        before = self._stat(path)
                        value = read_json(self._input(path))
                        if self._stat(path) != before:
                            raise ValueError('calibration changed during inventory')
                        for key, sizes in [('extrinsic', (16,)), ('intrinsic', (9, 12)), ('rect', (16,))]:
                            if key == 'rect' and key not in value:
                                continue
                            matrix = value.get(key)
                            if (not isinstance(matrix, list) or len(matrix) not in sizes
                                    or any(type(x) not in (int, float) or not math.isfinite(x) for x in matrix)):
                                raise ValueError('calibration must use finite flat row-major matrices')
                        for key in ('D', 'distortion', 'distortion_coefficients'):
                            if key in value and any(value[key]):
                                raise ValueError('viewer does not apply distortion; export undistorted images and matching K')
                        calibration[camera_name] = (path, value)
                        calibration_versions[str(path)] = before
            if len(extensions) > 1:
                raise ValueError('a scene must use one common camera image extension')
            description = read_json(self._input(folder / 'desc.json')) if (folder / 'desc.json').exists() else None
            scenes[scene] = dict(folder=folder, frames=frames, cameras=cameras, calibration=calibration,
                                  calibration_versions=calibration_versions,
                                  camera_ext=next(iter(extensions), '.jpg'), desc=description)
        if not scenes or len(scenes) > 128:
            raise ValueError('expected 1..128 exported scenes')
        return scenes

    def frame(self, scene, frame):
        name(scene); name(frame)
        if scene not in self.scenes or frame not in self.scenes[scene]['frames']:
            raise ValueError('unknown scene/frame')
        return self.scenes[scene]

    def metadata(self, scene):
        name(scene)
        value = self.scenes[scene]
        return dict(scene=scene, frames=list(value['frames']), boxtype='psr',
                    lidar_ext=next(iter(value['frames'].values())).suffix,
                    camera=list(value['cameras']), camera_ext=value['camera_ext'],
                    calib=dict(camera={k: v[1] for k, v in value['calibration'].items()}),
                    desc=self.scene_description(scene))

    def scene_description(self, scene):
        """Upstream header reads desc.scene; keep scene IDs and source JSON intact."""
        name(scene)
        original = self.scenes[scene]['desc']
        description = dict(original) if isinstance(original, dict) else {}
        description['scene'] = SCENE_LABELS.get(scene) or description.get('scene') or description.get('description') or scene
        return description

    def _source_paths(self, scene, frame):
        value = self.frame(scene, frame)
        paths = [value['frames'][frame], *[c[frame] for c in value['cameras'].values()],
                 *[p for p, _ in value['calibration'].values()]]
        candidate = value['folder'] / 'label' / (frame + '.json')
        if candidate.exists():
            paths.append(self._input(candidate))
        return paths

    def _versions(self, scene, frame):
        values = []
        for path in self._source_paths(scene, frame):
            values.append(dict(path=str(path.relative_to(self.repo)),
                               stat=self._stat(self._input(path))))
        return values

    @staticmethod
    def _stat(path):
        value = path.stat()
        return [value.st_dev, value.st_ino, value.st_size, value.st_mtime_ns, value.st_ctime_ns]

    def _sources(self, scene, frame):
        paths = self._source_paths(scene, frame)
        refs = [dict(path=str(p.relative_to(self.repo)), sha256=file_sha(self._input(p))) for p in paths]
        return refs, sha(encoded(refs))

    def _path(self, scene, frame):
        self.frame(scene, frame)
        path = self.output / scene / (frame + '.json')
        if path.is_symlink() or not path.resolve().is_relative_to(self.output):
            raise ValueError('redirected label output refused')
        return path

    def _ledger(self):
        atomic(self.ledger_file, encoded(dict(schema=REVIEW_SCHEMA, version=1, scope=SCOPE,
                                             output_root=str(self.output.relative_to(self.repo)),
                                             scene_root=str(self.scene_root.relative_to(self.repo)),
                                             updated_at=stamp(), frames=self.reviews)), self.ledger_root)

    def _event(self, value):
        path = self.output / 'events.jsonl'
        if path.is_symlink():
            raise ValueError('redirected audit log refused')
        with path.open('ab') as stream:
            stream.write(json.dumps(dict(at=stamp(), **value), ensure_ascii=False, allow_nan=False).encode() + b'\n')

    def _invalidate(self, scene, frame):
        self.reviews.pop(f'{scene}/{frame}', None)
        self._ledger()

    def load(self, scene, frame):
        with self.lock:
            path = self._path(scene, frame)
            if not path.exists():
                candidate = self.scenes[scene]['folder'] / 'label' / (frame + '.json')
                value = labels(read_json(self._input(candidate))) if candidate.exists() else []
                versions = self._versions(scene, frame)
                atomic(path, encoded(value), self.output)
                state = dict(schema='agps-annotation3d-draft-v1', scene=scene, frame=frame,
                             source_versions=versions, human_verified=False,
                             full_scene_3d_verified=False, review_status='unreviewed')
                atomic(self.output / '.review-state' / scene / (frame + '.json'), encoded(state), self.output)
            return labels(read_json(path))

    def state(self, scene, frame):
        with self.lock:
            self.load(scene, frame)
            path = self._path(scene, frame)
            digest = file_sha(path)
            draft = read_json(self.output / '.review-state' / scene / (frame + '.json'))
            source_changed = (self._versions(scene, frame) != draft['source_versions'] or any(
                self._stat(Path(p)) != v for p, v in self.scenes[scene]['calibration_versions'].items()))
            review = self.reviews.get(f'{scene}/{frame}')
            if review and (review['label_sha256'] != digest or source_changed):
                self._invalidate(scene, frame)
                review = None
            person_ids = []
            person_ledger = self.ledger_root / 'person_reviews.json'
            if person_ledger.exists():
                ledger = read_json(person_ledger)
                entry = ledger.get('frames', {}).get(f'{scene}/{frame}')
                if entry and entry.get('label_sha256') == digest and not source_changed:
                    person_ids = entry.get('approved_object_ids', [])
                elif (review and f'{scene}/{frame}' not in ledger.get('revoked_frames', {})
                      and not source_changed):
                    person_ids = [box['obj_id'] for box in self.load(scene, frame) if box['obj_type']=='Pedestrian']
            elif review and not source_changed:
                person_ids = [box['obj_id'] for box in self.load(scene, frame) if box['obj_type']=='Pedestrian']
            return dict(scene=scene, frame=frame, label_sha256=digest, review=review,
                        human_verified=review is not None, full_scene_3d_verified=False,
                        person_approved_object_ids=person_ids,
                        scope=SCOPE, source_changed=source_changed,
                        source_versions=draft['source_versions'])

    def peek(self, scene, frame):
        """Scene-wide ID/check lists must not copy/hash every raw scan."""
        path = self._path(scene, frame)
        candidate = self.scenes[scene]['folder'] / 'label' / (frame + '.json')
        return labels(read_json(path if path.exists() else self._input(candidate))) if path.exists() or candidate.exists() else []

    def save(self, batch):
        if not isinstance(batch, list) or not 1 <= len(batch) <= MAX_BATCH:
            raise ValueError('save requires 1..64 frame entries')
        prepared, identities = [], set()
        for item in batch:
            scene, frame = item['scene'], item['frame']
            self.frame(scene, frame)
            if (scene, frame) in identities:
                raise ValueError('duplicate frame in save request')
            identities.add((scene, frame))
            prepared.append((scene, frame, labels(item['annotation'])))
        with self.lock:
            for scene, frame, annotation in prepared:
                self.load(scene, frame)
                path, data = self._path(scene, frame), encoded(annotation)
                previous = path.read_bytes()
                if data != previous:
                    history = self.output / '.review-history' / scene / frame / (str(time.time_ns()) + '.json')
                    atomic(history, previous, self.output)
                    self._invalidate(scene, frame)  # Fail closed even if the next write fails.
                    atomic(path, data, self.output)
                    self._event(dict(action='edit_pending_review', scene=scene, frame=frame, label_sha256=sha(data)))
        return 'ok'

    def confirm(self, value):
        if (value.get('acknowledge') is not True or value.get('scope') != SCOPE
                or value.get('exhaustive_within_scope') is not True):
            raise ValueError('explicit limited-scope human acknowledgement required')
        reviewer = value.get('reviewer')
        if not isinstance(reviewer, str) or not reviewer.strip() or len(reviewer) > 128:
            raise ValueError('reviewer required')
        scene, frame = value['scene'], value['frame']
        with self.lock:
            source = self.frame(scene, frame)
            if not any(c in source['cameras'] and c in source['calibration'] for c in ('cam1', 'CAM01')):
                raise ValueError('front-view review requires cam1 image and calibration')
            state = self.state(scene, frame)
            if value.get('label_sha256') != state['label_sha256']:
                raise ValueError('label changed; reload and review the current contents')
            refs, fingerprint = self._sources(scene, frame)
            if self._versions(scene, frame) != state['source_versions'] or state['source_changed']:
                raise ValueError('source assets changed; export a new scene/review output')
            self._invalidate(scene, frame)
            entry = dict(scene=scene, frame=frame, label_path=str(self._path(scene, frame).relative_to(self.output)),
                         label_sha256=state['label_sha256'], reviewer=reviewer.strip(), reviewed_at=stamp(),
                         scope=SCOPE, review_status='reviewed', exhaustive_within_scope=True,
                         human_verified=True, full_scene_3d_verified=False,
                         source_fingerprint=fingerprint, source_files=refs,
                         action='explicit_frame_review_button')
            self.reviews[f'{scene}/{frame}'] = entry
            self._ledger()
            self._event(dict(action='human_reviewed_front_view', **{k: v for k, v in entry.items() if k != 'action'}))
            return entry

    def save_snapshot(self, value):
        """Save and return this exact normalized version under the same lock.

        Do not GET a later version and mistake it for the draft the reviewer saw.
        Concurrent clients editing the same frame must fail the subsequent SHA check.
        """
        with self.lock:
            self.save([value])
            path = self._path(value['scene'], value['frame'])
            return dict(scene=value['scene'], frame=value['frame'], label_sha256=file_sha(path))

    def confirm_person(self, value):
        """Explicit selected-object approval, separate from exhaustive frame review."""
        if value.get('acknowledge') is not True:
            raise ValueError('explicit selected-person acknowledgement required')
        scene, frame = value['scene'], value['frame']
        with self.lock:
            self.frame(scene, frame)
            if self.output != self.ledger_root / 'annotations/edited':
                raise ValueError('person-object review requires an annotation session output')
            state = self.state(scene, frame)
            if state['source_changed'] or value.get('label_sha256') != state['label_sha256']:
                raise ValueError('labels or source changed; reload and review current person box')
            # Imported only on an explicit action; no ML/native dependencies.
            import sys
            if str(ROOT) not in sys.path:
                sys.path.insert(0, str(ROOT))
            from calibration_system.annotation3d.person_review import confirm_person_objects
            entry = confirm_person_objects(self.ledger_root, scene, frame, value['object_ids'],
                reviewer=value.get('reviewer', ''), expected_label_sha256=state['label_sha256'])
            self._event(dict(action='human_reviewed_selected_person_objects', scene=scene, frame=frame,
                             object_ids=value['object_ids'], label_sha256=state['label_sha256']))
            return entry


class Server(ThreadingHTTPServer):
    daemon_threads = True
    request_queue_size = 16

    def __init__(self, store, port=8765, tool=TOOL):
        self.tool, self.store = Path(tool), store
        self.token = secrets.token_urlsafe(32)
        super().__init__(('127.0.0.1', port), Handler)


class Handler(BaseHTTPRequestHandler):
    server_version = 'Annotation3DLocalReview/1'

    def log_message(self, fmt, *args):
        print(fmt % args, flush=True)

    def _send(self, data, kind='application/json; charset=utf-8', code=200, nonce=None):
        self.send_response(code)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Referrer-Policy', 'no-referrer')
        self.send_header('Content-Security-Policy',
                         "default-src 'self'; connect-src 'self'; img-src 'self' data: blob:; "
                         "style-src 'self' 'unsafe-inline'; object-src 'none'; base-uri 'none'; frame-ancestors 'none'; "
                         "worker-src 'self' blob:; script-src 'self' 'unsafe-eval'" +
                         (f" 'nonce-{nonce}'" if nonce else ''))
        self.end_headers()
        self.wfile.write(data)

    def _json(self, value, code=200):
        self._send(encoded(value), code=code)

    def _host(self):
        port = self.server.server_port
        if self.headers.get('Host') not in (f'127.0.0.1:{port}', f'localhost:{port}'):
            raise ValueError('localhost Host required')

    def _asset(self, path):
        if path.stat().st_size > MAX_ASSET:
            raise ValueError('asset exceeds budget')
        self.send_response(200)
        kind = 'text/javascript' if path.suffix == '.js' else mimetypes.guess_type(path.name)[0] or 'application/octet-stream'
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(path.stat().st_size))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.end_headers()
        with path.open('rb') as stream:
            shutil.copyfileobj(stream, self.wfile, length=1024 * 1024)

    def do_GET(self):
        try:
            self._host()
            url = urlsplit(self.path)
            route, query = unquote(url.path), parse_qs(url.query)
            store = self.server.store
            def arg(key):
                values = query.get(key)
                if not values or len(values) != 1:
                    raise ValueError('one query argument required: ' + key)
                return name(values[0])
            if route in ('/', '/index.html'):
                nonce = secrets.token_urlsafe(24)
                html = (self.server.tool / 'index.html').read_text()
                html = html.replace('href="https://github.com/naurril/SUSTechPOINTS/blob/dev-auto-annotate/README_guide.md"', 'href="/help"')
                bootstrap = (f'<script nonce="{nonce}">window.annotationReviewToken={json.dumps(self.server.token)};</script>'
                             '<script src="/review-controls.js"></script>'
                             f'<script type="module" nonce="{nonce}">await tf.setBackend("cpu"); '
                             'if (typeof tf.ready === "function") await tf.ready(); '
                             'await import("/static/js/main.js");</script>')
                html = html.replace('<script type="module"  src="/static/js/main.js"></script>', bootstrap)
                self._send(html.encode(), 'text/html; charset=utf-8', nonce=nonce)
            elif route == '/health':
                self._json(dict(status='ready', bind='127.0.0.1', upstream_commit=COMMIT,
                                ml_server_enabled=False, review_scope=SCOPE, scenes=list(store.scenes)))
            elif route in ('/LICENSE', '/help'):
                path = self.server.tool / ('LICENSE' if route == '/LICENSE' else 'README_guide.md')
                self._send(path.read_bytes(), 'text/plain; charset=utf-8')
            elif route == '/review-controls.js':
                self._asset(DEPLOY / 'review_controls.js')
            elif route.startswith('/static/'):
                relative = route[len('/static/'):]
                parts = Path(relative).parts
                path = self.server.tool / 'public' / relative
                if not parts or any(p in ('.', '..') for p in parts) or not path.resolve().is_relative_to((self.server.tool / 'public').resolve()):
                    raise ValueError('invalid static asset path')
                if relative == 'js/main.js':
                    text = path.read_text().replace('pointsGlobalConfig.load();',
                        'pointsGlobalConfig.load(); pointsGlobalConfig.enablePreload=false;')
                    self._send(text.encode(), 'text/javascript')
                else:
                    self._asset(path)
            elif route == '/get_all_scene_desc':
                self._json({s: store.scene_description(s) for s in store.scenes})
            elif route == '/datameta':
                self._json([store.metadata(s) for s in store.scenes])
            elif route == '/scenemeta':
                self._json(store.metadata(arg('scene')))
            elif route in ('/load_annotation', '/review_state'):
                scene, frame = arg('scene'), arg('frame')
                self._json(store.load(scene, frame) if route == '/load_annotation' else store.state(scene, frame))
            elif route == '/load_ego_pose':
                value = store.frame(arg('scene'), arg('frame'))
                path = value['folder'] / 'ego_pose' / (arg('frame') + '.json')
                self._json(read_json(store._input(path)) if path.exists() else None)
            elif route == '/objs_of_scene':
                scene = arg('scene')
                counts = Counter((b['obj_type'], b['obj_id']) for frame in store.scenes[scene]['frames'] for b in store.peek(scene, frame))
                self._json([dict(category=c, id=i, count=n) for (c, i), n in counts.items()])
            elif route == '/checkscene':
                scene = arg('scene')
                messages = []
                for frame in store.scenes[scene]['frames']:
                    boxes = store.peek(scene, frame)
                    ids = Counter(b['obj_id'] for b in boxes)
                    messages.extend(dict(frame_id=frame, obj_id=i, desc='duplicate or missing object ID') for i, n in ids.items() if not i or n > 1)
                self._json(messages)
            elif route == '/reviews.json':
                with store.lock:
                    for key in list(store.reviews):
                        store.state(*key.split('/'))
                    self._json(read_json(store.ledger_file))
            elif route.startswith('/data/'):
                parts = route.split('/')[2:]
                if len(parts) == 3 and parts[1] == 'label' and parts[2].endswith('.json'):
                    self._json(store.load(parts[0], parts[2][:-5]))
                elif len(parts) == 3 and parts[1] == 'lidar':
                    value = store.frame(parts[0], Path(parts[2]).stem)
                    path = value['frames'][Path(parts[2]).stem]
                    if path.name != parts[2]:
                        raise ValueError('unknown lidar asset')
                    self._asset(store._input(path))
                elif len(parts) == 4 and parts[1] == 'camera':
                    value = store.frame(parts[0], Path(parts[3]).stem)
                    path = value['cameras'][name(parts[2])][Path(parts[3]).stem]
                    if path.name != parts[3]:
                        raise ValueError('unknown camera asset')
                    self._asset(store._input(path))
                else:
                    raise ValueError('asset is not part of the exported scene contract')
            else:
                self._json(dict(error='unsupported endpoint; ML/crop actions are disabled'), 404)
        except (ValueError, KeyError, OSError, TypeError) as exc:
            self._json(dict(error=str(exc)), 400)

    def do_POST(self):
        try:
            self._host()
            origin = self.headers.get('Origin')
            if origin and origin not in (f'http://127.0.0.1:{self.server.server_port}', f'http://localhost:{self.server.server_port}'):
                raise ValueError('cross-origin request refused')
            if not secrets.compare_digest(self.headers.get('X-Annotation3D-Token', ''), self.server.token):
                raise ValueError('local request token required')
            if self.headers.get('Content-Type', '').split(';')[0] != 'application/json':
                raise ValueError('application/json required')
            length = int(self.headers.get('Content-Length', '-1'))
            if not 0 <= length <= MAX_JSON:
                raise ValueError('invalid body budget')
            value = parse(self.rfile.read(length))
            route, store = urlsplit(self.path).path, self.server.store
            if route == '/saveworldlist':
                self._send(store.save(value).encode(), 'text/plain; charset=utf-8')
            elif route == '/save_review_draft':
                self._json(store.save_snapshot(value))
            elif route == '/loadworldlist':
                if not isinstance(value, list) or len(value) > MAX_BATCH:
                    raise ValueError('world list exceeds budget')
                self._json([dict(scene=w['scene'], frame=w['frame'], annotation=store.load(w['scene'], w['frame'])) for w in value])
            elif route == '/review_frame':
                self._json(store.confirm(value))
            elif route == '/review_person_objects':
                self._json(store.confirm_person(value))
            elif route == '/unreview_person_objects':
                if value.get('acknowledge') is not True:
                    raise ValueError('explicit person-review revocation acknowledgement required')
                with store.lock:
                    store.frame(value['scene'], value['frame'])
                    if store.output != store.ledger_root / 'annotations/edited':
                        raise ValueError('person-object review requires an annotation session output')
                    import sys
                    if str(ROOT) not in sys.path:
                        sys.path.insert(0, str(ROOT))
                    from calibration_system.annotation3d.person_review import revoke_person_objects
                    self._json(revoke_person_objects(store.ledger_root,value['scene'],value['frame']))
            elif route == '/unreview_frame':
                with store.lock:
                    store.frame(value['scene'], value['frame'])
                    store._invalidate(value['scene'], value['frame'])
                    store._event(dict(action='review_revoked', scene=value['scene'], frame=value['frame']))
                self._json(dict(human_verified=False))
            else:
                self._json(dict(error='ML/crop/automatic verification endpoints are disabled'), 404)
        except (ValueError, KeyError, OSError, TypeError) as exc:
            self._json(dict(error=str(exc)), 400)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('doctor', help='verify pin, license and isolated interpreter; no server')
    serve = commands.add_parser('serve', help='foreground localhost server; no real scene is selected by default')
    serve.add_argument('--scene-root', type=Path, required=True)
    serve.add_argument('--output', type=Path, required=True)
    serve.add_argument('--reviews-file', type=Path, help='Optional session/reviews.json; defaults to output/reviews.json')
    serve.add_argument('--port', type=int, default=8765)
    args = parser.parse_args(argv)
    info = verify_tool()
    if args.command == 'doctor':
        import sys
        info.update(python=sys.executable, isolated_environment=sys.prefix != sys.base_prefix,
                    server_running=False)
        print(json.dumps(info, indent=2))
        return 0
    if not 1024 <= args.port <= 65535:
        parser.error('port must be between 1024 and 65535')
    store = ReviewStore(args.scene_root, args.output, reviews_file=args.reviews_file)
    server = Server(store, args.port)
    print(f'URL: http://127.0.0.1:{server.server_port}/\nScope: {SCOPE}; saved labels remain unverified until explicit review.', flush=True)
    try:
        server.serve_forever(poll_interval=.25)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        store.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
