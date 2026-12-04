#!/usr/bin/env bash
# Compile the aarch64 runtime and any missing TensorRT plans on the aircraft.
set -euo pipefail

cd "$(dirname -- "$0")/.."
if [[ $(uname -m) != aarch64 || ! -r /etc/nv_tegra_release ]]; then
  printf '%s\n' 'Run this script on the Jetson that will load the engines.' >&2
  exit 1
fi

mkdir -p logs
trtexec=/usr/src/tensorrt/bin/trtexec
options=(--fp16 --skipInference --builderOptimizationLevel=1 --avgTiming=1 --memPoolSize=workspace:1800)

build_engine() {
  local model=$1 engine=$2
  shift 2
  if [[ ! -s $engine ]]; then
    "$trtexec" "${options[@]}" "--onnx=$model" "--saveEngine=$engine.new" "$@" \
      >"logs/$(basename "$engine" .plan)-engine.log" 2>&1
    mv -- "$engine.new" "$engine"
  fi
}

build_engine models/yolo11s.onnx models/yolo11s.plan
build_engine models/yolo11n.onnx models/yolo11n.plan
build_engine models/centerpoint_short_range/pts_voxel_encoder.onnx models/centerpoint_pfe.plan \
  --minShapes=input_features:1x32x10 --optShapes=input_features:4000x32x10 --maxShapes=input_features:64000x32x10
build_engine models/centerpoint_short_range/pts_backbone_neck_head_ln.onnx models/centerpoint_rpn.plan \
  --shapes=spatial_features:1x32x640x640

if [[ build_tools/centerpoint_kernels.cu -nt build_tools/libp450_centerpoint.so ]]; then
  /usr/local/cuda/bin/nvcc -std=c++17 --shared -Xcompiler=-fPIC -O3 -arch=sm_87 \
    build_tools/centerpoint_kernels.cu -o build_tools/libp450_centerpoint.so.new
  mv -- build_tools/libp450_centerpoint.so.new build_tools/libp450_centerpoint.so
fi
