"""Qt-owned OpenGL point batches, without an additional Python GL package."""
import ctypes

import numpy as np
from PyQt5.QtGui import QOpenGLBuffer, QOpenGLShader, QOpenGLShaderProgram


class GLPointBatch:
    def __init__(self, context):
        def function(name, result, *args):
            address = context.getProcAddress(name.encode("ascii"))
            if not address:
                raise RuntimeError("OpenGL function unavailable: " + name)
            return ctypes.CFUNCTYPE(result, *args)(int(address))

        self.draw = function("glDrawArrays", None, ctypes.c_uint, ctypes.c_int, ctypes.c_int)
        self.enable = function("glEnable", None, ctypes.c_uint)
        self.disable = function("glDisable", None, ctypes.c_uint)
        get_string = function("glGetString", ctypes.c_char_p, ctypes.c_uint)
        self.renderer = get_string(0x1F01).decode("ascii", "replace")
        self.desktop = not context.isOpenGLES()
        self.program = QOpenGLShaderProgram()
        vertex = """
            attribute vec2 position;
            attribute vec3 color;
            varying vec3 pointColor;
            uniform float pointSize;
            void main() {
                gl_Position = vec4(position, 0.0, 1.0);
                gl_PointSize = pointSize;
                pointColor = color;
            }
        """
        fragment = """
            #ifdef GL_ES
            precision mediump float;
            #endif
            varying vec3 pointColor;
            void main() {
                float radius = length(gl_PointCoord - vec2(0.5));
                if (radius > 0.5) discard;
                gl_FragColor = vec4(pointColor, 1.0);
            }
        """
        if not (self.program.addShaderFromSourceCode(QOpenGLShader.Vertex, vertex) and
                self.program.addShaderFromSourceCode(QOpenGLShader.Fragment, fragment) and
                self.program.link()):
            raise RuntimeError(self.program.log())
        self.buffer = QOpenGLBuffer(QOpenGLBuffer.VertexBuffer)
        if not self.buffer.create():
            raise RuntimeError("Cannot create point vertex buffer")
        self.buffer.setUsagePattern(QOpenGLBuffer.StreamDraw)

    def paint(self, pixels, colors, width, height, ratio, point_size):
        vertices = np.empty((len(pixels), 5), dtype=np.float32)
        vertices[:, 0] = pixels[:, 0] * (2.0 / width) - 1
        vertices[:, 1] = 1 - pixels[:, 1] * (2.0 / height)
        vertices[:, 2:] = colors[:, :3] / 255.0
        self.disable(0x0B71)  # GL_DEPTH_TEST: retain the existing projected view.
        if self.desktop:
            self.enable(0x8642)  # GL_PROGRAM_POINT_SIZE
            self.enable(0x8861)  # GL_POINT_SPRITE for compatibility contexts.
        self.program.bind()
        self.buffer.bind()
        data = vertices.tobytes()
        self.buffer.allocate(data, len(data))
        for name, offset, count in (("position", 0, 2), ("color", 8, 3)):
            self.program.enableAttributeArray(name)
            self.program.setAttributeBuffer(name, 0x1406, offset, count, 20)
        self.program.setUniformValue("pointSize", float(point_size * ratio))
        self.draw(0x0000, 0, len(vertices))  # GL_POINTS
        for name in ("position", "color"):
            self.program.disableAttributeArray(name)
        self.buffer.release()
        self.program.release()
        if self.desktop:
            self.disable(0x8642)
            self.disable(0x8861)

    def close(self):
        self.buffer.destroy()
        self.program.removeAllShaders()
