"""Compile the original two extensions required by PointPillar on this GPU."""
import os
from pathlib import Path
from setuptools import setup
from torch.utils.cpp_extension import BuildExtension, CUDAExtension

ROOT = Path(__file__).resolve().parents[2]
CODE = ROOT / 'data/xsim_pointpillars/runtime/L4DR'
os.chdir(CODE)
extensions = []
for name, files in {
    'iou3d_nms': ['iou3d_cpu.cpp', 'iou3d_nms_api.cpp', 'iou3d_nms.cpp', 'iou3d_nms_kernel.cu'],
    'roiaware_pool3d': ['roiaware_pool3d.cpp', 'roiaware_pool3d_kernel.cu'],
}.items():
    extensions.append(CUDAExtension('pcdet.ops.' + name + '.' + name + '_cuda',
        [str(CODE / 'pcdet/ops' / name / 'src' / f) for f in files],
        extra_compile_args={'cxx': ['-O2'], 'nvcc': ['-O2']}))
setup(name='xsim_pointpillars_native_ops', ext_modules=extensions,
      cmdclass={'build_ext': BuildExtension})
