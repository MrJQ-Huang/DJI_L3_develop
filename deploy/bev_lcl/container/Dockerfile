FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive PIP_DISABLE_PIP_VERSION_CHECK=1 PYTHONDONTWRITEBYTECODE=1
RUN apt-get update && apt-get install -y --no-install-recommends python3 python3-dev python3-venv build-essential ninja-build git ca-certificates libglib2.0-0 libgl1 libgomp1 && rm -rf /var/lib/apt/lists/*
RUN python3 -m venv /opt/bev
ARG BEV_UID=2001
ARG BEV_GID=2001
RUN groupadd --gid ${BEV_GID} bev && useradd --uid ${BEV_UID} --gid ${BEV_GID} --create-home bev && chown -R bev:bev /opt/bev
ENV PATH=/opt/bev/bin:/usr/local/cuda/bin:$PATH CUDA_HOME=/usr/local/cuda TORCH_CUDA_ARCH_LIST=11.0 MAX_JOBS=4
WORKDIR /workspace
USER bev
LABEL org.agps.role="isolated-bev-lcl" org.agps.bundle="20261105"
