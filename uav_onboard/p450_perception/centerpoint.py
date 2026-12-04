"""Run Autoware's short-range CenterPoint bundle on TensorRT 10."""

import ctypes as ct
from pathlib import Path

import numpy as np
import yaml

from models import MODELS, ROOT, cuda_function


MANIFEST = MODELS / 'centerpoint_short_range/ml_package.param.yaml'
PFE = MODELS / 'centerpoint_pfe.plan'
HEAD = MODELS / 'centerpoint_rpn.plan'
C = ct.c_void_p


def load_parameters(manifest=MANIFEST):
    with Path(manifest).open(encoding='utf-8') as file:
        values = yaml.safe_load(file)['/**']['ros__parameters']['model_params']
    if values['point_feature_size'] != 4 or values['encoder_in_feature_size'] != 10:
        raise ValueError('This CenterPoint implementation requires the Autoware XYZT/10-feature bundle')
    if values['has_variance'] or values['has_twist']:
        raise ValueError('Expected the short-range CenterPoint head layout')
    return values


def decode_head(head, parameters, confidence, circle_nms=0.5):
    heat = head['heatmap'][0]
    person_index = parameters['class_names'].index('PEDESTRIAN')
    person = heat[person_index]
    min_logit = np.log(confidence / (1 - confidence))
    y, x = np.nonzero(person >= min_logit)
    if not len(x):
        return np.empty((0, 8), dtype=np.float32)
    choices = np.argmax(heat[:, y, x], axis=0) == person_index
    y, x = y[choices], x[choices]
    if len(x) > 512:
        max_indices = np.argpartition(person[y, x], -512)[-512:]
        y, x = y[max_indices], x[max_indices]
    offsets = head['reg'][0][:, y, x]
    dimensions = np.exp(head['dim'][0][:, y, x])
    rotation = head['rot'][0][:, y, x]
    cloud_range = parameters['point_cloud_range']
    factor = parameters['downsample_factor']
    vx, vy, _ = parameters['voxel_size']
    boxes = np.column_stack((vx * factor * (x + offsets[0]) + cloud_range[0],
                             vy * factor * (y + offsets[1]) + cloud_range[1],
                             head['height'][0, 0, y, x], dimensions[1], dimensions[0], dimensions[2],
                             np.arctan2(rotation[0], rotation[1]), 1 / (1 + np.exp(-person[y, x]))))
    boxes = boxes[np.isfinite(boxes).all(axis=1)]
    ordered = boxes[np.argsort(-boxes[:, 7])]
    result = []
    while len(ordered) and len(result) < 128:
        box, ordered = ordered[0], ordered[1:]
        result.append(box)
        ordered = ordered[np.square(ordered[:, :2] - box[:2]).sum(axis=1) > circle_nms**2]
    return np.asarray(result, dtype=np.float32).reshape(-1, 8)


class CenterPointPerson:
    def __init__(self, encoder_path=PFE, head_path=HEAD):
        import tensorrt as trt

        self.params = load_parameters()
        self.bounds = np.asarray(self.params['point_cloud_range'], dtype=np.float32)
        self.voxel = np.asarray(self.params['voxel_size'], dtype=np.float32)
        self.nx, self.ny, nz = (int(x) for x in np.rint((self.bounds[3:] - self.bounds[:3]) / self.voxel))
        if nz != 1:
            raise ValueError('CenterPoint requires exactly one vertical voxel')
        self.area = self.nx * self.ny
        self.limit = self.params['max_voxel_size']
        self.point_capacity = 250_000
        cuda = ct.CDLL('/usr/local/cuda/lib64/libcudart.so.12')
        kernels = ct.CDLL(str(ROOT / 'build_tools/libp450_centerpoint.so'))
        self.set_device = cuda_function(cuda, 'cudaSetDevice', ct.c_int)
        self.alloc = cuda_function(cuda, 'cudaMalloc', ct.POINTER(C), ct.c_size_t)
        self.free = cuda_function(cuda, 'cudaFree', C)
        self.copy = cuda_function(cuda, 'cudaMemcpyAsync', C, C, ct.c_size_t, ct.c_int, C)
        create_stream = cuda_function(cuda, 'cudaStreamCreateWithFlags', ct.POINTER(C), ct.c_uint)
        self.destroy_stream = cuda_function(cuda, 'cudaStreamDestroy', C)
        self.sync = cuda_function(cuda, 'cudaStreamSynchronize', C)
        self.prepare = cuda_function(kernels, 'p450_centerpoint_prepare', C, ct.c_int, ct.c_int, ct.c_int,
                                     C, C, ct.c_int, C, C, C, C, C, C)
        self.scatter = cuda_function(kernels, 'p450_centerpoint_scatter', C, C, ct.c_int, ct.c_int, C, C)
        self.buffers = []
        self.stream = C()
        self.encoder = self.head = self.encoder_engine = self.head_engine = None
        self.set_device(0)
        try:
            create_stream(ct.byref(self.stream), 1)
            self.logger = trt.Logger(trt.Logger.ERROR)
            self.runtime = trt.Runtime(self.logger)
            self.encoder_engine = self.runtime.deserialize_cuda_engine(Path(encoder_path).read_bytes())
            self.head_engine = self.runtime.deserialize_cuda_engine(Path(head_path).read_bytes())
            if self.encoder_engine is None or self.head_engine is None:
                raise RuntimeError('Could not load both CenterPoint TensorRT engines')
            self.encoder = self.encoder_engine.create_execution_context()
            self.head = self.head_engine.create_execution_context()
            if self.encoder is None or self.head is None:
                raise RuntimeError('Could not create CenterPoint execution contexts')
            if (self.encoder_engine.get_tensor_dtype('input_features') != trt.float32 or
                    self.encoder_engine.get_tensor_dtype('pillar_features') != trt.float32 or
                    self.head_engine.get_tensor_dtype('spatial_features') != trt.float32):
                raise RuntimeError('CenterPoint kernel inputs require FP32 bindings with FP16 network execution')
            self.points = self.allocate(self.point_capacity * 16)
            self.counts = self.allocate(self.area * 4)
            self.slots = self.allocate(self.area * 32 * 16)
            self.total = self.allocate(4)
            self.cells = self.allocate(self.limit * 4)
            self.features = self.allocate(self.limit * 32 * 10 * 4)
            self.pillars = self.allocate(self.limit * 32 * 4)
            self.bev = self.allocate(self.area * 32 * 4)
            self.bind(self.encoder, 'input_features', self.features)
            self.bind(self.encoder, 'pillar_features', self.pillars)
            if not self.head.set_input_shape('spatial_features', (1, 32, self.ny, self.nx)):
                raise RuntimeError('CenterPoint head shape does not match its manifest')
            self.bind(self.head, 'spatial_features', self.bev)
            self.outputs = {}
            for index in range(self.head_engine.num_io_tensors):
                name = self.head_engine.get_tensor_name(index)
                if self.head_engine.get_tensor_mode(name) == trt.TensorIOMode.OUTPUT:
                    output = np.empty(tuple(self.head.get_tensor_shape(name)),
                                      dtype=trt.nptype(self.head_engine.get_tensor_dtype(name)))
                    device = self.allocate(output.nbytes)
                    self.bind(self.head, name, device)
                    self.outputs[name] = output, device
        except Exception:
            self.close()
            raise

    def allocate(self, size):
        pointer = C()
        self.alloc(ct.byref(pointer), size)
        self.buffers.append(pointer)
        return pointer

    @staticmethod
    def bind(context, name, pointer):
        if not context.set_tensor_address(name, pointer.value):
            raise RuntimeError(f'Could not bind the CenterPoint tensor {name}')

    def detect_ground(self, points, confidence=0.28):
        if not len(points):
            return np.empty((0, 8), dtype=np.float32)
        self.set_device(0)
        # The pinned Autoware variant takes XYZT. It does not take raw reflectivity.
        xyzt = np.ascontiguousarray(points[-self.point_capacity:, :][:, [0, 1, 2, 4]], dtype=np.float32)
        self.copy(self.points, xyzt.ctypes.data, xyzt.nbytes, 1, self.stream)
        self.prepare(self.points, len(xyzt), self.nx, self.ny, self.bounds.ctypes.data, self.voxel.ctypes.data,
                     self.limit, self.counts, self.slots, self.total, self.cells, self.features, self.stream)
        count = ct.c_int()
        self.copy(ct.cast(ct.byref(count), C), self.total, 4, 2, self.stream)
        self.sync(self.stream)
        count = min(count.value, self.limit)
        if not count:
            return np.empty((0, 8), dtype=np.float32)
        if not self.encoder.set_input_shape('input_features', (count, 32, 10)):
            raise RuntimeError('Could not set the CenterPoint active pillar count')
        if not self.encoder.execute_async_v3(self.stream.value):
            raise RuntimeError('CenterPoint pillar encoder failed')
        self.scatter(self.pillars, self.cells, count, self.area, self.bev, self.stream)
        if not self.head.execute_async_v3(self.stream.value):
            raise RuntimeError('CenterPoint detection head failed')
        for name, (host, device) in self.outputs.items():
            if name != 'vel':
                self.copy(host.ctypes.data, device, host.nbytes, 2, self.stream)
        self.sync(self.stream)
        return decode_head({name: value[0] for name, value in self.outputs.items()}, self.params, confidence)

    def close(self):
        self.set_device(0)
        if self.stream:
            self.sync(self.stream)
        self.encoder = self.head = self.encoder_engine = self.head_engine = None
        self.runtime = None
        for pointer in self.buffers:
            self.free(pointer)
        self.buffers.clear()
        if self.stream:
            self.destroy_stream(self.stream)
            self.stream = C()
