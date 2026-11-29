"""Depth-buffered OpenGL map with a bounded software fallback for headless Qt."""

import ctypes
import math

import numpy as np
from PyQt5.QtCore import QPointF, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QMatrix4x4, QOpenGLBuffer, QOpenGLShader, QOpenGLShaderProgram, QPainter, QPen, QSurfaceFormat
from PyQt5.QtWidgets import QOpenGLWidget, QStackedLayout, QWidget

from .object_fusion import BOX_EDGES, COLORS, UAV_BLIND_SPOT, corners


BACKGROUND = QColor('#0c1725')


def rgb(color):
    value = QColor(color)
    return value.red(), value.green(), value.blue()


def live_vertices(snapshot, mode):
    view = snapshot.map
    if view is None:
        return np.empty((0, 6), np.float32)
    shade = view.colors
    if mode == '高度':
        z = np.clip(view.points[:, 2] / 3.6, 0, 1)
        shade = np.column_stack((60 + 195 * z, 210 - 60 * z, 255 - 145 * z))
    elif mode == '反射率':
        value = np.clip(view.points[:, 3] / 255, 0, 1) * 205 + 45
        shade = np.repeat(value[:, None], 3, axis=1)
    return np.ascontiguousarray(np.column_stack((view.points[:, :3], shade / 255)), dtype=np.float32)


def geometry(snapshot, selected):
    out = []
    def line(a, b, color):
        value = tuple(item / 255 for item in rgb(color))
        out.extend(((*a, *value), (*b, *value)))
    for tick in range(-15, 21):
        line((tick, -15, 0), (tick, 15, 0), '#243647')
        if tick <= 15:
            line((-15, tick, 0), (20, tick, 0), '#243647')
    angles = np.linspace(0, math.tau, 65)
    for distance in (5, 10, 15):
        route = [(distance * math.cos(a), distance * math.sin(a), .015) for a in angles]
        for a, b in zip(route, route[1:]):
            line(a, b, '#425d75')
    for angle in (-math.pi / 3, math.pi / 3):
        line((0, 0, .028), (15 * math.cos(angle), 15 * math.sin(angle), .028), '#6999b9')
    body = corners((-.6, 0., .67, 3.9, 1.65, 1.33, 0.))
    for a, b in BOX_EDGES:
        line(body[a], body[b], '#95b5d9')
    for a, b in zip(snapshot.trail, snapshot.trail[1:]):
        line(a, b, '#2ee59d')
    uav = snapshot.world_from_ground
    if uav is not None:
        pose = snapshot.uav.cloud.metadata.get('pose', {}) if snapshot.uav.cloud else {}
        height = pose.get('uav_height_m', .4)
        def aircraft(coordinate):
            return tuple(uav[:3, :3] @ coordinate + uav[:3, 3])
        tip = [.28, -.28]
        for x in tip:
            for y in tip:
                p = (x, y, height)
                line(aircraft((0., 0., height)), aircraft(p), '#ffe2a3')
                circle = [(x + .09*math.cos(a), y + .09*math.sin(a), height) for a in angles[::4]]
                for a, b in zip(circle, circle[1:]):
                    line(aircraft(a), aircraft(b), '#ffe2a3')
        camera = snapshot.uav.camera.value if snapshot.uav.camera else None
        optical = snapshot.world_from_uav_optical
        if optical is not None and camera and camera.k[0] > 0 and camera.k[4] > 0:
            rays = np.array([[(x-camera.k[2])/camera.k[0], (y-camera.k[5])/camera.k[4], 1.]
                             for x, y in ((0, 0), (camera.width, 0), (camera.width, camera.height), (0, camera.height))])
            pyramid = (rays * 1.8) @ optical[:3, :3].T + optical[:3, 3]
            origin = optical[:3, 3]
            for i, endpoint in enumerate(pyramid):
                line(origin, endpoint, '#bf9c65')
                line(endpoint, pyramid[(i + 1) % 4], '#bf9c65')
    for target in snapshot.targets:
        outline = corners(target.box)
        color = '#fff4cf' if selected == target.identity else COLORS[target.role]
        for a, b in BOX_EDGES:
            line(outline[a], outline[b], color)
        x, y, z = target.box[:3]
        vx, vy = target.velocity_xy
        line((x, y, z), (x + vx, y + vy, z), color)
        line((x, y, .03), (x, y, z), color)
    return np.asarray(out, np.float32).reshape(-1, 6)


class ViewState:
    def __init__(self):
        self.mode = '补盲来源'
        self.yaw = -135.
        self.pitch = 55.
        self.radius = 26.
        self.center = np.array([3., 0., .5])
        self.drag = None
        self.selected = None
        self.follow = False
        self.bev = False
        self.snapshot = None

    def matrix(self, width, height):
        center = self.center.copy()
        if self.follow and self.snapshot is not None and self.snapshot.world_from_ground is not None:
            center = (np.asarray(self.snapshot.trail[-1]) if self.snapshot.trail
                      else self.snapshot.world_from_ground[:3, 3])
        a, h = np.deg2rad([self.yaw, self.pitch])
        camera = center + self.radius * np.array([math.cos(a)*math.cos(h), math.sin(a)*math.cos(h), math.sin(h)])
        front = center - camera
        front /= np.linalg.norm(front)
        side = np.cross(front, [0., 0., 1.])
        side /= np.linalg.norm(side)
        up = np.cross(side, front)
        view = np.eye(4)
        view[:3, :3] = np.array([side, up, -front])
        view[:3, 3] = -view[:3, :3] @ camera
        aspect = max(width, 1) / max(height, 1)
        f = 1 / np.tan(np.deg2rad(44) / 2)
        near, far = .2, 160.
        projection = np.array([[f/aspect, 0, 0, 0], [0, f, 0, 0],
                               [0, 0, (far+near)/(near-far), (2*far*near)/(near-far)], [0, 0, -1, 0.]])
        if self.bev:
            span = self.radius / f
            projection = np.diag([1 / (span * aspect), 1 / span, -2 / (far - near), 1.])
            projection[2, 3] = -(far + near) / (far - near)
        return projection @ view

    def preset(self, stamp):
        self.bev = stamp == '全局俯视'
        self.follow = stamp == '跟随无人机'
        self.center = np.array([3., 0., .5])
        self.yaw, self.pitch, self.radius = (-90., 89.9, 25.) if self.bev else (-165., 36., 21.)


def project(xyz, matrix, width, height):
    screen = xyz @ matrix[:3, :3].T + matrix[:3, 3]
    w = xyz @ matrix[3, :3] + matrix[3, 3]
    finite = w > .15
    screen /= np.maximum(w[:, None], .15)
    pix = (screen[:, :2] * [.5*width, -.5*height]) + [.5*width, .5*height]
    return pix, screen[:, 2], finite


class Interaction:
    def mousePressEvent(self, event):
        self.state.drag = event.pos()

    def mouseMoveEvent(self, event):
        if self.state.drag is None:
            return
        delta = event.pos() - self.state.drag
        self.state.drag = event.pos()
        if event.buttons() & Qt.RightButton:
            self.state.center[:2] += np.array([delta.y(), -delta.x()]) * self.state.radius / 450
        elif event.buttons() & Qt.LeftButton:
            self.state.yaw -= delta.x() * .35
            self.state.pitch = np.clip(self.state.pitch + delta.y() * .35, 8., 88.)
        self.update()

    def mouseReleaseEvent(self, _event):
        self.state.drag = None

    def wheelEvent(self, event):
        self.state.radius = float(np.clip(self.state.radius * np.exp(-event.angleDelta().y()/850), 2.0, 100.))
        self.update()

    def labels(self, painter, matrix):
        scene = self.state.snapshot
        if scene is None:
            return
        selected = next((t for t in scene.targets if t.identity == self.state.selected), None)
        if selected is not None:
            pixels, _, visible = project(corners(selected.box), matrix, self.width(), self.height())
            painter.setPen(QPen(QColor('#fff4cf'), 2.5))
            for a, b in BOX_EDGES:
                if visible[a] and visible[b]:
                    painter.drawLine(QPointF(*pixels[a]), QPointF(*pixels[b]))
        items = [(t.box[0], t.box[1], t.box[2]+t.box[5]*.60, COLORS[t.role],
                  f'#{t.identity} 补盲' if t.role == UAV_BLIND_SPOT else f'#{t.identity}') for t in scene.targets]
        items += [(float(value), 0., .04, '#9fb3c9', f'{value} m') for value in (5, 10, 15)]
        pix, _, mask = project(np.array([t[:3] for t in items]), matrix, self.width(), self.height())
        for xy, keep, item in zip(pix, mask, items):
            if keep and 0 <= xy[0] < self.width() and 0 <= xy[1] < self.height():
                painter.setPen(QColor(item[3]))
                painter.drawText(QPointF(*xy), item[4])


class SoftwareMap(Interaction, QWidget):
    def __init__(self, state):
        super().__init__()
        self.state = state

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), BACKGROUND)
        scene = self.state.snapshot
        if scene is None:
            painter.setPen(QColor('#b3c7dc'))
            painter.drawText(self.rect(), Qt.AlignCenter, '等待车端点云与无人机位姿')
            return
        matrix = self.state.matrix(self.width(), self.height())
        vertices = live_vertices(scene, self.state.mode)
        vertices = vertices[::max(1, (len(vertices) + 15_000 - 1) // 15_000)]
        if scene.map is not None and len(scene.map.foreground):
            raw = scene.map.foreground[:6000, :3]
            vertices = np.vstack((vertices, np.c_[raw, np.tile([.96, .64, .28], (len(raw), 1))]))
        xy, depth, keep = project(vertices[:, :3], matrix, self.width(), self.height())
        keep &= ((xy >= 0) & (xy < (self.width(), self.height()))).all(axis=1)
        indices = np.flatnonzero(keep)
        for i in indices[np.argsort(depth[indices])[::-1]]:
            painter.setPen(QColor(*np.round(vertices[i, 3:] * 255).astype(int).tolist()))
            painter.drawPoint(QPointF(*xy[i]))
        lines = geometry(scene, self.state.selected)
        pix, _, mask = project(lines[:, :3], matrix, self.width(), self.height())
        for i in range(0, len(lines), 2):
            if mask[i] and mask[i+1]:
                painter.setPen(QPen(QColor(*np.round(lines[i, 3:] * 255).astype(int).tolist()), 1.2))
                painter.drawLine(QPointF(*pix[i]), QPointF(*pix[i+1]))
        self.labels(painter, matrix)


class AirGroundGLMapView(Interaction, QOpenGLWidget):
    failed = pyqtSignal()

    def __init__(self, state=None):
        super().__init__()
        self.state = state or ViewState()
        surface = QSurfaceFormat(self.format())
        surface.setDepthBufferSize(24)
        self.setFormat(surface)
        self.gpu = None
        self.signature = None
        self.dynamic_revision = None

    def initializeGL(self):
        try:
            context = self.context()
            def proc(name, types):
                address = context.getProcAddress(name.encode())
                if not address:
                    raise RuntimeError(name)
                return ctypes.CFUNCTYPE(None, *types)(int(address))
            self.gl_draw = proc('glDrawArrays', (ctypes.c_uint, ctypes.c_int, ctypes.c_int))
            self.gl_enable = proc('glEnable', (ctypes.c_uint,))
            self.gl_disable = proc('glDisable', (ctypes.c_uint,))
            self.gl_clear = proc('glClear', (ctypes.c_uint,))
            self.gl_background = proc('glClearColor', (ctypes.c_float,) * 4)
            self.program = QOpenGLShaderProgram()
            vertex = """
                attribute vec3 position;
                attribute vec3 color;
                varying vec3 sampleColor;
                uniform mat4 mvp;
                uniform float pointSize;
                void main() { gl_Position=mvp*vec4(position,1.0); gl_PointSize=pointSize; sampleColor=color; }
            """
            fragment = """
                #ifdef GL_ES
                  precision mediump float;
                #endif
                varying vec3 sampleColor;
                void main() { gl_FragColor=vec4(sampleColor,1.0); }
            """
            if not (self.program.addShaderFromSourceCode(QOpenGLShader.Vertex, vertex)
                    and self.program.addShaderFromSourceCode(QOpenGLShader.Fragment, fragment)
                    and self.program.link()):
                raise RuntimeError(self.program.log())
            self.gpu = [(QOpenGLBuffer(QOpenGLBuffer.VertexBuffer), 0) for _ in range(3)]
            for buffer, _ in self.gpu:
                if not buffer.create():
                    raise RuntimeError('OpenGL 缓冲创建失败')
            context.aboutToBeDestroyed.connect(self.cleanup)
        except (RuntimeError, AttributeError, TypeError):
            self.gpu = None
            self.failed.emit()

    def cleanup(self):
        if self.gpu is None:
            return
        self.makeCurrent()
        for buffer, _ in self.gpu:
            buffer.destroy()
        self.program.removeAllShaders()
        self.gpu = None
        self.doneCurrent()

    def upload(self, slot, vertices):
        buffer, _ = self.gpu[slot]
        buffer.bind()
        values = vertices.tobytes()
        buffer.allocate(values, len(values))
        buffer.release()
        self.gpu[slot] = buffer, len(vertices)

    def paintGL(self):
        if self.gpu is None:
            return
        self.gl_background(.047, .09, .145, 1.)
        self.gl_clear(0x00004000 | 0x00000100)
        scene = self.state.snapshot
        if scene is None:
            return
        matrix = self.state.matrix(self.width(), self.height())
        signature = (id(scene.map.points) if scene.map is not None else None, self.state.mode)
        if self.signature != signature:
            self.upload(0, live_vertices(scene, self.state.mode))
            self.signature = signature
        fg_signature = id(scene.map.foreground) if scene.map is not None else None
        if getattr(self, 'foreground_signature', -1) != fg_signature:
            self.foreground_signature = fg_signature
            fg = scene.map.foreground[:, :3] if scene.map is not None else np.empty((0, 3))
            self.upload(1, np.column_stack((fg, np.tile([.97, .66, .3], (len(fg), 1)))).astype(np.float32))
        geometry_version = id(scene), self.state.selected
        if self.dynamic_revision != geometry_version:
            self.upload(2, geometry(scene, self.state.selected))
            self.dynamic_revision = geometry_version
        self.gl_enable(0x0B71)
        if not self.context().isOpenGLES():
            self.gl_enable(0x8642)
        self.program.bind()
        self.program.setUniformValue('mvp', QMatrix4x4(*matrix.ravel().tolist()))
        self.program.setUniformValue('pointSize', float(2.2 * self.devicePixelRatioF()))
        for i, (buffer, count) in enumerate(self.gpu):
            if not count:
                continue
            buffer.bind()
            for name, offset in (('position', 0), ('color', 12)):
                self.program.enableAttributeArray(name)
                self.program.setAttributeBuffer(name, 0x1406, offset, 3, 24)
            self.gl_draw(0x0001 if i == 2 else 0x0000, 0, count)
            buffer.release()
        self.program.release()
        self.gl_disable(0x0B71)
        painter = QPainter(self)
        self.labels(painter, matrix)
        painter.end()


class MapViewport(QWidget):
    def __init__(self):
        super().__init__()
        self.state = ViewState()
        self.stack = QStackedLayout(self)
        self.software = SoftwareMap(self.state)
        self.stack.addWidget(self.software)
        self.gl = None
        from PyQt5.QtWidgets import QApplication
        if QApplication.platformName() not in ('offscreen', 'minimal'):
            self.gl = AirGroundGLMapView(self.state)
            self.stack.addWidget(self.gl)
            self.stack.setCurrentWidget(self.gl)
            self.gl.failed.connect(self._software, Qt.QueuedConnection)

    def _software(self):
        self.stack.setCurrentWidget(self.software)

    def showEvent(self, event):
        super().showEvent(event)
        if self.gl:
            from PyQt5.QtCore import QTimer
            QTimer.singleShot(150, self._check_context)

    def _check_context(self):
        if self.gl is not None and self.isVisible() and not self.gl.isValid():
            self._software()

    def update_scene(self, snapshot, selected=None):
        self.state.snapshot = snapshot
        self.state.selected = selected
        self.stack.currentWidget().update()

    def preset(self, name):
        self.state.preset(name)
        self.stack.currentWidget().update()

    def color_mode(self, name):
        self.state.mode = name
        self.stack.currentWidget().update()
