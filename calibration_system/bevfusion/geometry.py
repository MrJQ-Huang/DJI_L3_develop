"""BEVFusion uses the leveled LiDAR origin, without the VoD height shift."""
import numpy as np
from calibration_system.bev.geometry import Geometry
from calibration_system.bev.protocol import Unavailable


class FusionGeometry(Geometry):
    def __init__(self,config,session=None):
        super().__init__(config,session)
        if not np.allclose(self.T[:3,3],0,atol=1e-9,rtol=0):
            raise Unavailable('needs_geometry','bevfusion_requires_lidar_origin_no_vod_translation')
        if self.intensity['scale']!=1 or self.intensity['offset']!=0:
            raise Unavailable('needs_geometry','bevfusion_measured_intensity_must_remain_unscaled')

    def prepare(self,points4):
        self.authorize()
        points=np.asarray(points4,dtype=np.float32)
        if points.ndim!=2 or points.shape[1]!=4 or not len(points) or not np.isfinite(points).all():
            raise Unavailable('needs_input','finite_measured_Nx4_points_required')
        result=np.zeros((len(points),5),np.float32)
        result[:,:3]=points[:,:3]@self.T[:3,:3].T
        result[:,3]=points[:,3]
        keep=np.all((result[:,:3]>=(-54,-54,-5))&(result[:,:3]<(54,54,3)),axis=1)
        if not keep.any():raise Unavailable('waiting_input','no_points_in_bevfusion_range')
        return np.ascontiguousarray(result[keep])

    def provenance(self):
        return dict(super().provenance(),origin_policy='leveled_lidar_origin_no_translation',
            temporal_policy='single_complete_scan_trial',model_family='official_bevfusion')
