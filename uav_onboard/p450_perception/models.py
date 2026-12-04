"""Jetson inference backends for COCO person and KITTI pedestrian."""

import ctypes as ct
from pathlib import Path

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parent
MODELS = ROOT / 'models'
PILLAR_BUILD = ROOT / 'build_tools/CUDA-PointPillars/build'
CUDA_POINTER = ct.c_void_p


def cuda_function(library, name, *parameters):
    function = getattr(library, name)
    function.argtypes = parameters
    function.restype = ct.c_int

    def checked(*args):
        result = function(*args)
        if result:
            raise RuntimeError(f'{name} failed with CUDA error {result}')

    return checked


class YoloPerson:
    """Run the static 640-pixel YOLO11 TensorRT engine without PyTorch."""

    def __init__(self, name='yolo11s', engine_path=None):
        import tensorrt as trt

        if name not in ('yolo11s', 'yolo11n'):
            raise ValueError(f'Unsupported RGB model: {name}')
        engine_path = engine_path or MODELS / f'{name}.plan'
        cuda = ct.CDLL('/usr/local/cuda/lib64/libcudart.so.12')
        self.set_device = cuda_function(cuda, 'cudaSetDevice', ct.c_int)
        self.release = cuda_function(cuda, 'cudaFree', CUDA_POINTER)
        self.allocate = cuda_function(cuda, 'cudaMalloc', ct.POINTER(CUDA_POINTER), ct.c_size_t)
        create_stream = cuda_function(cuda, 'cudaStreamCreateWithPriority', ct.POINTER(CUDA_POINTER),
                                      ct.c_uint, ct.c_int)
        priority_range = cuda_function(cuda, 'cudaDeviceGetStreamPriorityRange',
                                       ct.POINTER(ct.c_int), ct.POINTER(ct.c_int))
        self.destroy_stream = cuda_function(cuda, 'cudaStreamDestroy', CUDA_POINTER)
        self.synchronize = cuda_function(cuda, 'cudaStreamSynchronize', CUDA_POINTER)
        self.copy = cuda_function(cuda, 'cudaMemcpyAsync', CUDA_POINTER, CUDA_POINTER,
                                  ct.c_size_t, ct.c_int, CUDA_POINTER)
        self.stream = CUDA_POINTER()
        self.device = {}
        self.host = {}
        self.set_device(0)
        try:
            self.logger = trt.Logger(trt.Logger.ERROR)
            self.runtime = trt.Runtime(self.logger)
            self.engine = self.runtime.deserialize_cuda_engine(Path(engine_path).read_bytes())
            if self.engine is None:
                raise RuntimeError('Could not load the YOLO engine')
            self.context = self.engine.create_execution_context()
            if self.context is None:
                raise RuntimeError('Could not create the YOLO execution context')
            low, high = ct.c_int(), ct.c_int()
            priority_range(ct.byref(low), ct.byref(high))
            create_stream(ct.byref(self.stream), 1, high.value)
            for index in range(self.engine.num_io_tensors):
                name = self.engine.get_tensor_name(index)
                shape = tuple(self.engine.get_tensor_shape(name))
                dtype = trt.nptype(self.engine.get_tensor_dtype(name))
                self.host[name] = np.empty(shape, dtype=dtype)
                self.device[name] = CUDA_POINTER()
                self.allocate(ct.byref(self.device[name]), self.host[name].nbytes)
                if not self.context.set_tensor_address(name, self.device[name].value):
                    raise RuntimeError(f'Could not bind YOLO tensor {name}')
                if self.engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT:
                    self.input_name = name
                else:
                    self.output_name = name
            if self.host[self.input_name].shape != (1, 3, 640, 640):
                raise RuntimeError('Unexpected YOLO engine input shape')
            if self.host[self.output_name].shape != (1, 84, 8400):
                raise RuntimeError('Unexpected YOLO engine output shape')
        except Exception:
            self.close()
            raise

    def detect(self, bgr, confidence=0.35):
        self.set_device(0)
        height, width = bgr.shape[:2]
        scale = 640 / max(width, height)
        new_width, new_height = round(width * scale), round(height * scale)
        left, top = (640 - new_width) // 2, (640 - new_height) // 2
        canvas = np.full((640, 640, 3), 114, dtype=np.uint8)
        canvas[top:top + new_height, left:left + new_width] = cv2.resize(bgr, (new_width, new_height))
        source = self.host[self.input_name]
        np.multiply(canvas[:, :, ::-1].transpose(2, 0, 1), 1 / 255.0, out=source[0])
        target = self.host[self.output_name]
        self.copy(self.device[self.input_name], source.ctypes.data, source.nbytes, 1, self.stream)
        if not self.context.execute_async_v3(self.stream.value):
            raise RuntimeError('YOLO inference failed')
        self.copy(target.ctypes.data, self.device[self.output_name], target.nbytes, 2, self.stream)
        self.synchronize(self.stream)

        scores = target[0, 4]  # COCO person is class 0.
        selected = scores >= confidence
        if not selected.any():
            return []
        boxes = target[0, :4].T[selected].astype(np.float32)
        scores = scores[selected].astype(np.float32).tolist()
        boxes[:, :2] -= boxes[:, 2:] / 2
        keep = cv2.dnn.NMSBoxes(boxes.tolist(), scores, confidence, 0.45)
        results = []
        for index in np.asarray(keep).reshape(-1):
            x, y, dx, dy = boxes[index]
            x1 = max(0, min(width - 1, round((x - left) / scale)))
            y1 = max(0, min(height - 1, round((y - top) / scale)))
            x2 = max(0, min(width - 1, round((x + dx - left) / scale)))
            y2 = max(0, min(height - 1, round((y + dy - top) / scale)))
            if x2 > x1 and y2 > y1:
                results.append((x1, y1, x2, y2, scores[index]))
        return results

    def close(self):
        self.set_device(0)
        if self.stream:
            self.synchronize(self.stream)
        self.context = None
        for pointer in self.device.values():
            if pointer:
                self.release(pointer)
        self.device.clear()
        if self.stream:
            self.destroy_stream(self.stream)
            self.stream = CUDA_POINTER()
        self.engine = None
        self.runtime = None


def lidar_xyzi(message, normalize=True):
    # Read only the named float fields, respecting point and row padding.
    columns = ('x', 'y', 'z', 'intensity')
    fields = {field.name: field for field in message.fields}
    if any(name not in fields or fields[name].datatype != 7 for name in columns):
        raise ValueError('MID-360S cloud is missing float x, y, z or intensity')
    byte_order = '>' if message.is_bigendian else '<'
    dtype = np.dtype({'names': columns, 'formats': [f'{byte_order}f4'] * 4,
                      'offsets': [fields[name].offset for name in columns],
                      'itemsize': message.point_step})
    cloud = np.ndarray((message.height, message.width), dtype=dtype, buffer=message.data,
                       strides=(message.row_step, message.point_step))
    points = np.column_stack([cloud[name].reshape(-1) for name in columns]).astype(np.float32)
    if normalize:
        points[:, 3] *= 1 / 255.0
    return np.ascontiguousarray(points[np.isfinite(points).all(axis=1)])


class PointPillarsPerson:
    def __init__(self, engine_path=MODELS / 'pointpillar.plan', nms_threshold=0.20):
        # The dependency registers the NVIDIA PillarScatter plugin at load time.
        self.library = ct.CDLL(str(PILLAR_BUILD / 'libp450_pillar.so'))
        self.open_detector = self.library.p450_pillar_open_configured
        self.open_detector.argtypes = [ct.c_char_p, ct.c_float]
        self.open_detector.restype = CUDA_POINTER
        self.detect_points = self.library.p450_pillar_detect
        self.detect_points.argtypes = [CUDA_POINTER, CUDA_POINTER, ct.c_int,
                                       ct.c_float, CUDA_POINTER, ct.c_int]
        self.detect_points.restype = ct.c_int
        self.close_detector = self.library.p450_pillar_close
        self.close_detector.argtypes = [CUDA_POINTER]
        self.close_detector.restype = None
        self.handle = self.open_detector(str(engine_path).encode(), nms_threshold)
        if not self.handle:
            raise RuntimeError('Could not load the PointPillars engine')
        self.output = np.empty((128, 8), dtype=np.float32)

    def detect(self, points, confidence=0.30):
        count = self.detect_points(self.handle, points.ctypes.data, len(points), confidence,
                                   self.output.ctypes.data, len(self.output))
        if count < 0:
            raise RuntimeError('PointPillars inference failed')
        return self.output[:count].copy()

    def detect_ground(self, points, confidence=0.30):
        return detect_hemispheres(points, self.detect, confidence)

    def close(self):
        if self.handle:
            self.close_detector(self.handle)
            self.handle = None


def detect_hemispheres(points, infer, confidence):
    candidates = []
    for direction in (1, -1):
        selected = np.ascontiguousarray(points[points[:, 0] * direction >= -0.4, :4], dtype=np.float32)
        if not len(selected):
            continue
        selected[:, :2] *= direction
        selected[:, 0] += 0.4
        selected[:, 2] -= 1.73
        selected[:, 3] = np.sqrt(np.clip(selected[:, 3], 0, 255) / 255.0) * 0.55
        boxes = infer(selected, confidence)
        boxes[:, 0] -= 0.4
        boxes[:, :2] *= direction
        boxes[:, 2] += 1.73
        if direction < 0:
            boxes[:, 6] = (boxes[:, 6] + 2 * np.pi) % (2 * np.pi) - np.pi
        candidates.append(boxes)
    if not candidates:
        return np.empty((0, 8), dtype=np.float32)
    selected = []
    for box in sorted(np.concatenate(candidates), key=lambda row: row[7], reverse=True):
        if all(np.linalg.norm(box[:2] - other[:2]) >= 0.35 or abs(box[2] - other[2]) >= 0.45
               for other in selected):
            selected.append(box)
    return np.asarray(selected, dtype=np.float32).reshape(-1, 8)
