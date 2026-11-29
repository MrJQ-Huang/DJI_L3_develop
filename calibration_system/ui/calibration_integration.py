"""Device ownership boundary between the full application's native pages."""
from calibration_system.integrated_calibration.lidar.page import LidarPage


class ManagedLidarPage(LidarPage):
    def start(self):
        calibration = getattr(self.window(), "cam_lidar_page", None)
        if calibration and (calibration.lidar.active or calibration.has_running_processes()):
            self._on_rosbag_status("联合标定正在占用设备，请先停止该页采集或任务")
            return
        super().start()
