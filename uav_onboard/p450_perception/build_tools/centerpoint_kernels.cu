#include <cuda_runtime.h>

namespace {
constexpr int points_per_pillar = 32;
constexpr int encoder_features = 10;
constexpr int pillar_channels = 32;
constexpr int threads = 256;

__global__ void bin_points(const float4 *points, int count, int nx, int ny,
                           float3 min, float3 max, float3 voxel, int *counts, float4 *slots) {
  int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= count) return;
  float4 p = points[i];
  if (!(p.x >= min.x && p.x < max.x && p.y >= min.y && p.y < max.y &&
        p.z >= min.z && p.z < max.z)) return;
  int x = __float2int_rd((p.x - min.x) / voxel.x);
  int y = __float2int_rd((p.y - min.y) / voxel.y);
  if (x >= nx || y >= ny) return;
  int cell = y * nx + x;
  int index = atomicAdd(&counts[cell], 1);
  if (index < points_per_pillar) slots[cell * points_per_pillar + index] = p;
}

__global__ void encode_pillars(const int *counts, const float4 *slots, int nx, int ny,
                               float3 min, float3 voxel, int limit, int *total,
                               int *cells, float *features) {
  int cell = blockIdx.x * blockDim.x + threadIdx.x;
  if (cell >= nx * ny || counts[cell] == 0) return;
  int position = atomicAdd(total, 1);
  if (position >= limit) return;
  cells[position] = cell;
  int count = ::min(counts[cell], points_per_pillar);
  const float4 *src = slots + cell * points_per_pillar;
  float3 mean{0, 0, 0};
  for (int i = 0; i < count; ++i) {
    mean.x += src[i].x;
    mean.y += src[i].y;
    mean.z += src[i].z;
  }
  mean.x /= count;
  mean.y /= count;
  mean.z /= count;
  float3 center{min.x + (cell % nx + 0.5f) * voxel.x,
                min.y + (cell / nx + 0.5f) * voxel.y, min.z + 0.5f * voxel.z};
  float *dst = features + position * points_per_pillar * encoder_features;
  for (int i = 0; i < points_per_pillar; ++i) {
    if (i >= count) {
      for (int j = 0; j < encoder_features; ++j) dst[i * encoder_features + j] = 0;
      continue;
    }
    float4 point = src[i];
    float values[] = {point.x, point.y, point.z, point.w, point.x - mean.x,
                      point.y - mean.y, point.z - mean.z, point.x - center.x,
                      point.y - center.y, point.z - center.z};
    for (int j = 0; j < encoder_features; ++j) dst[i * encoder_features + j] = values[j];
  }
}

__global__ void scatter_pillars(const float *pillars, const int *cells, int count, int area, float *bev) {
  int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i < count * pillar_channels) bev[(i % pillar_channels) * area + cells[i / pillar_channels]] = pillars[i];
}
}  // namespace

extern "C" int p450_centerpoint_prepare(const float *points, int count, int nx, int ny,
                                        const float *host_range, const float *host_voxel, int limit,
                                        int *counts, float4 *slots, int *total, int *cells,
                                        float *features, cudaStream_t stream) {
  auto result = cudaMemsetAsync(counts, 0, nx * ny * sizeof(int), stream);
  if (result != cudaSuccess) return result;
  result = cudaMemsetAsync(total, 0, sizeof(int), stream);
  if (result != cudaSuccess) return result;
  float3 min{host_range[0], host_range[1], host_range[2]};
  float3 max{host_range[3], host_range[4], host_range[5]};
  float3 voxel{host_voxel[0], host_voxel[1], host_voxel[2]};
  bin_points<<<(count + threads - 1) / threads, threads, 0, stream>>>(
      reinterpret_cast<const float4 *>(points), count, nx, ny, min, max, voxel, counts, slots);
  result = cudaGetLastError();
  if (result != cudaSuccess) return result;
  encode_pillars<<<(nx * ny + threads - 1) / threads, threads, 0, stream>>>(
      counts, slots, nx, ny, min, voxel, limit, total, cells, features);
  return cudaGetLastError();
}

extern "C" int p450_centerpoint_scatter(const float *pillars, const int *cells, int count,
                                        int area, float *bev, cudaStream_t stream) {
  auto result = cudaMemsetAsync(bev, 0, area * pillar_channels * sizeof(float), stream);
  if (result != cudaSuccess) return result;
  scatter_pillars<<<(count * pillar_channels + threads - 1) / threads, threads, 0, stream>>>(
      pillars, cells, count, area, bev);
  return cudaGetLastError();
}
