# Immutable dependency layer reused; all later writes belong to BEVFusion only.
FROM agps-bev-lcl:runtime-20261105
ENV PYTHONPATH=/workspace/data/bevfusion/workspaces/mmdetection3d:/workspace PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
ENV CUDA_HOME=/usr/local/cuda TORCH_CUDA_ARCH_LIST=11.0 MAX_JOBS=4
WORKDIR /workspace
LABEL org.agps.role="isolated-bevfusion" org.agps.service="bevfusion"
