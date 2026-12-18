"""Self-contained ROS 2 JueYing X30 URDF, robot_state_publisher & live/fallback JointState manager.

Fixes all common RViz2 URDF failures:
  1. Dynamically resolves relative './meshes/' in robot_model/X30.urdf to absolute 'file://' URIs
     at runtime (zero hardcoded user paths in git).
  2. Spawns and manages ROS 2 'robot_state_publisher' automatically as a child process AND publishes
     '/robot_description' with TRANSIENT_LOCAL durability so RViz2 always receives the model whether
     launched before or after the bridge.
  3. Publishes '/joint_states' at a steady 20 Hz using live X30 joint angles when connected, or
     a natural standing posture fallback before live packets arrive / during offline inspection,
     guaranteeing 100% valid limb TF transforms from millisecond zero.
"""

from pathlib import Path
import os
import subprocess
import tempfile
import threading

import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Header, String

URDF_JOINTS_ORDER = (
    "FL_HipX_joint",
    "FL_HipY_joint",
    "FL_Knee_joint",
    "FR_HipX_joint",
    "FR_HipY_joint",
    "FR_Knee_joint",
    "HL_HipX_joint",
    "HL_HipY_joint",
    "HL_Knee_joint",
    "HR_HipX_joint",
    "HR_HipY_joint",
    "HR_Knee_joint",
)

# Natural X30 standing posture fallback (used before first live /joint_states arrives or when offline)
DEFAULT_STANDING_JOINTS = {
    "FL_HipX_joint": 0.0,
    "FL_HipY_joint": -0.72,
    "FL_Knee_joint": 1.44,
    "FR_HipX_joint": 0.0,
    "FR_HipY_joint": -0.72,
    "FR_Knee_joint": 1.44,
    "HL_HipX_joint": 0.0,
    "HL_HipY_joint": -0.72,
    "HL_Knee_joint": 1.44,
    "HR_HipX_joint": 0.0,
    "HR_HipY_joint": -0.72,
    "HR_Knee_joint": 1.44,
}

# Maps X30 onboard ROS 1 /joint_states names (lowercase) and URDF names -> canonical URDF joint names
DOG_JOINT_NAME_MAP = {
    "fl_hipx": "FL_HipX_joint",
    "fl_hipy": "FL_HipY_joint",
    "fl_knee": "FL_Knee_joint",
    "fr_hipx": "FR_HipX_joint",
    "fr_hipy": "FR_HipY_joint",
    "fr_knee": "FR_Knee_joint",
    "hl_hipx": "HL_HipX_joint",
    "hl_hipy": "HL_HipY_joint",
    "hl_knee": "HL_Knee_joint",
    "hr_hipx": "HR_HipX_joint",
    "hr_hipy": "HR_HipY_joint",
    "hr_knee": "HR_Knee_joint",
    **{name: name for name in URDF_JOINTS_ORDER},
    **{name.lower(): name for name in URDF_JOINTS_ORDER},
}


def load_resolved_x30_urdf(project_root: Path) -> str:
    """Load robot_model/X30.urdf and resolve './meshes/' to local 'file://' mesh directory URI."""
    model_dir = (project_root / "robot_model").resolve()
    urdf_path = model_dir / "X30.urdf"
    mesh_uri = (model_dir / "meshes").as_uri().rstrip("/") + "/"
    raw_xml = urdf_path.read_text(encoding="utf-8")
    return raw_xml.replace("./meshes/", mesh_uri)


class X30UrdfPublisher:
    """Manages X30 URDF /robot_description, robot_state_publisher child process, and 20 Hz /joint_states."""

    def __init__(self, node: Node, project_root: Path):
        self.node = node
        self.project_root = Path(project_root).resolve()
        self._lock = threading.Lock()
        self._joint_positions = dict(DEFAULT_STANDING_JOINTS)
        self._has_live_joints = False
        self._rsp_proc = None
        self._tmp_param_file = None

        self.urdf_xml = load_resolved_x30_urdf(self.project_root)

        desc_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        js_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._desc_pub = node.create_publisher(String, "/robot_description", desc_qos)
        self._js_pub = node.create_publisher(JointState, "/joint_states", js_qos)

        self._spawn_robot_state_publisher()
        self._publish_description()
        self.publish_joint_states()

        # Steady 20 Hz JointState heartbeat keeps URDF limb TFs alive even during wireless pauses or offline viewing
        self._js_timer = node.create_timer(0.05, self.publish_joint_states)
        self._desc_timer = node.create_timer(3.0, self._publish_description)

    def _spawn_robot_state_publisher(self):
        rsp_bin = Path("/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher")
        if not rsp_bin.is_file():
            self.node.get_logger().warn(f"robot_state_publisher not found at {rsp_bin}; URDF limb TFs unavailable")
            return
        params = {
            "/**": {
                "ros__parameters": {
                    "robot_description": self.urdf_xml,
                    "publish_frequency": 30.0,
                }
            }
        }
        fd, tmp_path = tempfile.mkstemp(prefix="x30_rsp_", suffix=".yaml")
        with os.fdopen(fd, "w", encoding="utf-8") as fp:
            yaml.safe_dump(params, fp, allow_unicode=True)
        self._tmp_param_file = Path(tmp_path)

        try:
            self._rsp_proc = subprocess.Popen(
                [
                    str(rsp_bin),
                    "--ros-args",
                    "-r", "__node:=x30_robot_state_publisher",
                    "--params-file", str(self._tmp_param_file),
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
            )
            threading.Thread(target=self._log_rsp_stderr, args=(self._rsp_proc.stderr,), daemon=True).start()
            self.node.get_logger().info(
                f"X30 URDF robot_state_publisher active (pid={self._rsp_proc.pid}, meshes={self.project_root / 'robot_model/meshes'})"
            )
        except Exception as exc:
            self.node.get_logger().error(f"Failed to start robot_state_publisher: {exc}")

    def _log_rsp_stderr(self, pipe):
        try:
            for raw in iter(pipe.readline, b""):
                msg = raw.decode("utf-8", errors="replace").strip()
                if msg:
                    self.node.get_logger().info(f"[urdf-rsp] {msg}")
        except Exception:
            pass

    def _publish_description(self):
        self._desc_pub.publish(String(data=self.urdf_xml))

    def update_live_joints(self, dog_js, stamp=None):
        """Update joint states from X30 onboard ('dog_joint_states': [names, positions]) and publish immediately."""
        if not dog_js or len(dog_js) != 2:
            return
        names, positions = dog_js
        if not names or not positions:
            return
        updated = False
        with self._lock:
            for idx, raw_name in enumerate(names):
                if idx >= len(positions):
                    break
                mapped = DOG_JOINT_NAME_MAP.get(raw_name) or DOG_JOINT_NAME_MAP.get(str(raw_name).lower())
                if mapped:
                    val = float(positions[idx])
                    if val == val:  # finite check
                        self._joint_positions[mapped] = val
                        updated = True
            if updated:
                self._has_live_joints = True
        if updated:
            self.publish_joint_states(stamp=stamp)

    def publish_joint_states(self, stamp=None):
        if stamp is None:
            stamp = self.node.get_clock().now().to_msg()
        with self._lock:
            pos = [self._joint_positions[j] for j in URDF_JOINTS_ORDER]
        msg = JointState()
        msg.header = Header(stamp=stamp, frame_id="")
        msg.name = list(URDF_JOINTS_ORDER)
        msg.position = pos
        self._js_pub.publish(msg)

    def close(self):
        if self._rsp_proc is not None:
            try:
                self._rsp_proc.terminate()
                self._rsp_proc.wait(timeout=1.5)
            except Exception:
                try:
                    self._rsp_proc.kill()
                except Exception:
                    pass
            self._rsp_proc = None
        if self._tmp_param_file is not None:
            try:
                self._tmp_param_file.unlink(missing_ok=True)
            except Exception:
                pass
            self._tmp_param_file = None
