#include <cuda_runtime_api.h>

#include <memory>
#include <new>

#include "pointpillar/pointpillar.hpp"

namespace {
struct Detector {
  std::shared_ptr<pointpillar::lidar::Core> core;
  cudaStream_t stream{};

  ~Detector() {
    if (stream) cudaStreamSynchronize(stream);
    core.reset();
    if (stream) cudaStreamDestroy(stream);
  }
};
}  // namespace

extern "C" void *p450_pillar_open_configured(const char *engine_path, float nms_threshold) {
  auto detector = std::unique_ptr<Detector>(new (std::nothrow) Detector);
  if (!detector || cudaSetDevice(0) != cudaSuccess ||
      cudaStreamCreateWithFlags(&detector->stream, cudaStreamNonBlocking) != cudaSuccess) {
    return nullptr;
  }

  pointpillar::lidar::CoreParameter params;
  auto &voxel = params.voxelization;
  voxel.min_range = nvtype::Float3(0, -39.68f, -3);
  voxel.max_range = nvtype::Float3(69.12f, 39.68f, 1);
  voxel.voxel_size = nvtype::Float3(0.16f, 0.16f, 4);
  voxel.grid_size = voxel.compute_grid_size(voxel.max_range, voxel.min_range, voxel.voxel_size);
  voxel.max_voxels = 10000;  // The ONNX model has 10000 input pillars.
  voxel.max_points_per_voxel = 32;
  voxel.max_points = 300000;
  voxel.num_feature = 4;
  params.lidar_model = engine_path;
  params.lidar_post.min_range = voxel.min_range;
  params.lidar_post.max_range = voxel.max_range;
  params.lidar_post.feature_size = nvtype::Int2(voxel.grid_size.x / 2, voxel.grid_size.y / 2);
  params.lidar_post.nms_thresh = nms_threshold;
  detector->core = pointpillar::lidar::create_core(params);
  return detector->core ? detector.release() : nullptr;
}

extern "C" void *p450_pillar_open(const char *engine_path) {
  return p450_pillar_open_configured(engine_path, 0.20f);
}

extern "C" int p450_pillar_detect(void *handle, const float *points, int point_count,
                                  float confidence, float *output, int outputs) {
  auto *detector = static_cast<Detector *>(handle);
  if (!detector || point_count < 0 || cudaSetDevice(0) != cudaSuccess) return -1;
  if (point_count == 0) return 0;

  const auto boxes = detector->core->forward(points, point_count, detector->stream);
  if (cudaStreamSynchronize(detector->stream) != cudaSuccess) return -1;
  int count = 0;
  for (const auto &box : boxes) {
    if (box.id != 1 || box.score < confidence) continue;  // OpenPCDet KITTI Pedestrian.
    if (count == outputs) break;
    const float values[] = {box.x, box.y, box.z, box.w, box.l, box.h, box.rt, box.score};
    for (int i = 0; i < 8; ++i) output[count * 8 + i] = values[i];
    ++count;
  }
  return count;
}

extern "C" void p450_pillar_close(void *handle) {
  cudaSetDevice(0);
  delete static_cast<Detector *>(handle);
}
