#!/usr/bin/python3
"""Start AT128P ROS2 driver when needed and stop only the owned process."""

import os
import signal
import subprocess
import time
from datetime import datetime
from pathlib import Path


TOPIC = "/at128p/lidar_points"
LEGACY_START_SCRIPT = Path.home() / "lidar_radar_drive_ubuntu22.04/scripts/start.sh"
DEFAULT_START_SCRIPT = Path(os.environ.get(
    "AT128P_START_SCRIPT",
    str(LEGACY_START_SCRIPT if LEGACY_START_SCRIPT.is_file()
        else Path(__file__).resolve().with_name("start_local_lidar.sh")),
))


def topic_has_message(timeout=2.0):
    try:
        result = subprocess.run(
            ["ros2", "topic", "echo", TOPIC, "--once", "--no-arr"],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=timeout,
        )
        return result.returncode == 0
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return False


def topic_has_publisher():
    try:
        result = subprocess.run(
            ["ros2", "topic", "info", TOPIC],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=4,
        )
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return False
    if result.returncode != 0:
        return False
    for line in result.stdout.splitlines():
        if line.strip().startswith("Publisher count:"):
            try:
                return int(line.split(":", 1)[1].strip()) > 0
            except ValueError:
                return False
    return False


class AT128PDriver:
    def __init__(self, save_root, start_script=DEFAULT_START_SCRIPT, startup_timeout=25.0):
        self.save_root = Path(save_root).expanduser().resolve()
        self.start_script = Path(start_script).expanduser().resolve()
        self.startup_timeout = float(startup_timeout)
        self.process = None
        self.log_handle = None
        self.log_path = None
        self.started_here = False

    def ensure_ready(self):
        if topic_has_message(3.0):
            print(f"AT128P已有有效点云：{TOPIC}；复用现有驱动。", flush=True)
            return "existing"
        if topic_has_publisher():
            raise RuntimeError(
                f"检测到{TOPIC}发布者，但3秒内没有点云；请检查AT128P网络或已有驱动，"
                "不会重复启动第二个驱动。")
        if not self.start_script.is_file():
            raise RuntimeError(f"AT128P启动脚本不存在：{self.start_script}")

        log_dir = self.save_root / "logs"
        log_dir.mkdir(parents=True, exist_ok=True)
        self.log_path = log_dir / (
            "at128p_driver_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".log")
        self.log_handle = self.log_path.open("w", encoding="utf-8")
        print(f"未检测到AT128P点云，正在自动启动驱动；日志：{self.log_path}", flush=True)
        self.process = subprocess.Popen(
            ["bash", str(self.start_script), "at128p"],
            stdin=subprocess.DEVNULL,
            stdout=self.log_handle,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        self.started_here = True
        deadline = time.monotonic() + self.startup_timeout
        try:
            while time.monotonic() < deadline:
                if self.process.poll() is not None:
                    raise RuntimeError(
                        f"AT128P驱动提前退出（代码{self.process.returncode}），请检查{self.log_path}")
                if topic_has_message(2.0):
                    print(f"AT128P驱动已就绪：{TOPIC}", flush=True)
                    return "started"
            raise RuntimeError(
                f"{self.startup_timeout:.0f}秒内未收到AT128P点云，请检查网络和{self.log_path}")
        except Exception:
            self.stop()
            raise

    def stop(self):
        if self.started_here and self.process is not None and self.process.poll() is None:
            print("正在关闭本次上位机自动启动的AT128P驱动…", flush=True)
            try:
                os.killpg(os.getpgid(self.process.pid), signal.SIGINT)
                self.process.wait(timeout=12)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                if self.process.poll() is None:
                    try:
                        os.killpg(os.getpgid(self.process.pid), signal.SIGTERM)
                        self.process.wait(timeout=5)
                    except (ProcessLookupError, subprocess.TimeoutExpired):
                        if self.process.poll() is None:
                            os.killpg(os.getpgid(self.process.pid), signal.SIGKILL)
                            self.process.wait(timeout=3)
        if self.log_handle is not None and not self.log_handle.closed:
            self.log_handle.close()
