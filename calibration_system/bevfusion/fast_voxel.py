"""Order-preserving hard voxelization using native coordinates and GPU sorting.

The pinned deterministic CUDA reference scans earlier points quadratically.
This implementation keeps its native coordinate kernel, first-appearance voxel
order, first-K point order, zero padding and capacity semantics. It never drops
extra points, changes voxel size, quantizes features or changes coordinate axes.
"""
import importlib


def build_fast_voxelizer(original, torch):
    if original.max_num_points < 1 or not original.deterministic:
        raise ValueError('only deterministic hard voxelization is supported')
    coordinate_fn = importlib.import_module(type(original).__module__).dynamic_voxelize

    class OrderedVoxelizer(torch.nn.Module):
        def __init__(self):
            super().__init__()
            self.voxel_size = list(original.voxel_size)
            self.point_cloud_range = list(original.point_cloud_range)
            self.max_num_points = original.max_num_points
            self.max_voxels = original.max_voxels
            self.deterministic = True
            self.grid_size = original.grid_size.clone()
            self.grid_x, self.grid_y = (int(self.grid_size[i]) for i in (0, 1))
            self.train(original.training)

        @torch.no_grad()
        def forward(self, points):
            if points.ndim != 2 or points.shape[1] < 3 or points.dtype != torch.float32 or not points.is_cuda:
                raise ValueError('native CUDA float32 NC point features required')
            capacity = self.max_voxels[0 if self.training else 1]
            if capacity < 1:
                raise ValueError('positive hard voxel capacity required')
            coords = torch.zeros((len(points), 3), device=points.device, dtype=torch.int32)
            if len(points):
                coordinate_fn(points.contiguous(), coords, self.voxel_size, self.point_cloud_range, 3)
            valid_indices = torch.nonzero(coords[:, 0] >= 0, as_tuple=False).flatten()
            if not len(valid_indices):
                return (points.new_zeros((0, self.max_num_points, points.shape[1])), coords[:0],
                        torch.zeros(0, device=points.device, dtype=torch.int32))
            valid_coords = coords[valid_indices].long()
            keys = valid_coords[:, 0] + self.grid_x * (valid_coords[:, 1] + self.grid_y * valid_coords[:, 2])
            order = torch.argsort(keys, stable=True)
            sorted_keys, indices = keys[order], valid_indices[order]
            first = torch.ones(len(indices), dtype=torch.bool, device=points.device)
            first[1:] = sorted_keys[1:] != sorted_keys[:-1]
            starts = torch.nonzero(first, as_tuple=False).flatten()
            group = first.long().cumsum(0) - 1
            first_points = indices[starts]
            voxel_order = torch.argsort(first_points)
            group_to_voxel = torch.empty_like(voxel_order)
            group_to_voxel[voxel_order] = torch.arange(len(starts), device=points.device)
            point_voxel = group_to_voxel[group]
            point_rank = torch.arange(len(indices), device=points.device) - starts[group]
            count = min(len(starts), capacity)
            keep = (point_rank < self.max_num_points) & (point_voxel < count)
            voxels = points.new_zeros((count, self.max_num_points, points.shape[1]))
            voxels[point_voxel[keep], point_rank[keep]] = points[indices[keep]]
            ends = torch.cat((starts[1:], starts.new_tensor([len(indices)])))
            sizes = (ends - starts)[voxel_order[:count]].clamp_max(self.max_num_points).int()
            return voxels, coords[first_points[voxel_order[:count]]].contiguous(), sizes

    return OrderedVoxelizer()
