"""Perception page: native preview plus independently supervised full ROS clouds.

Main-window hook: construct PerceptionLidarPage(...), then call
configure_fusion(session, runtime_dir) with paths visible inside the GUI container.
No ROS imports or device queries run in the Qt process.
"""
import hashlib
import json
from pathlib import Path
import sys
import time
import uuid

import numpy as np
from PyQt5.QtCore import QProcess, QProcessEnvironment, QTimer
from PyQt5.QtWidgets import QLabel

from calibration_system.perception.calibration import load_session
from calibration_system.ui.calibration_integration import ManagedLidarPage


class PerceptionLidarPage(ManagedLidarPage):
    def __init__(self, parent=None, log_bus=None, fixed_model=None):
        self._fixed_model = None
        self._fusion = None
        super().__init__(parent, log_bus=log_bus)
        self.rosbag.setup_script = Path(__file__).resolve().parents[2] / "scripts/perception/lidar_ros_setup.bash"
        self._fusion_spec = None
        self.fusion_session = QLabel("测距登记：未配置；联合标定中打开会话不会自动启用测距。", self)
        self.fusion_session.setWordWrap(True)
        self.layout().insertWidget(1, self.fusion_session)
        self.fusion_state = QLabel("完整点云桥接：未配置标定会话", self)
        self.fusion_state.setWordWrap(True)
        self.layout().insertWidget(1, self.fusion_state)
        self.fusion_process = QProcess(self)
        self.fusion_process.setProcessChannelMode(QProcess.MergedChannels)
        self.fusion_process.started.connect(self._bootstrap_fusion)
        self.fusion_process.readyReadStandardOutput.connect(self._read_fusion_log)
        self.fusion_process.finished.connect(self._fusion_finished)
        self.fusion_process.errorOccurred.connect(self._fusion_error)
        self._fusion_stop_requested = False
        self._fusion_stop_timer = QTimer(self)
        self._fusion_stop_timer.setSingleShot(True)
        self._fusion_stop_timer.timeout.connect(self._terminate_fusion)
        self._fusion_kill_timer = QTimer(self)
        self._fusion_kill_timer.setSingleShot(True)
        self._fusion_kill_timer.timeout.connect(self.fusion_process.kill)
        self.fusion_timer = QTimer(self)
        self.fusion_timer.setInterval(1000)
        self.fusion_timer.timeout.connect(self._heartbeat_fusion)
        self.controller.active_changed.connect(self._driver_active_changed)
        self.model_selector.currentTextChanged.connect(self._fusion_model_changed)
        self._topic_labels = [label for label in self.findChildren(QLabel)
                              if "/hesai/points" in label.text()]
        if fixed_model is not None:
            if fixed_model not in ("AT128", "QT128"):
                raise ValueError("unsupported fixed LiDAR model")
            self.model_selector.setCurrentText(fixed_model)
            self._fixed_model = fixed_model
            self._refresh_model_enabled()

    def _refresh_model_enabled(self):
        super()._refresh_model_enabled()
        if self._fixed_model is not None:
            self.model_selector.setEnabled(False)
            self.model_selector.setToolTip("在上方 AT128 / QT128 标签页切换；两台雷达可同时采集")

    def configure_fusion(self, session, runtime_dir, *, cloud_directory=None,
                         up_vector=(0, 0, 1), timestamp_uncertainty=0.0):
        """Configure while idle; default cloud output is runtime_dir/clouds.

        up_vector is the verified up direction in the driver's LiDAR frame.
        QA failures remain enforced by FusionEngine; this page never overrides QA.
        """
        if self.controller.active or self.rosbag.active or self.fusion_process.state() != QProcess.NotRunning:
            raise RuntimeError("请先停止本页采集/录制/回放，再切换融合配置")
        if (not np.isfinite(up_vector).all() or len(up_vector) != 3
                or not np.isclose(np.linalg.norm(up_vector), 1, atol=1e-4)
                or not np.isfinite(timestamp_uncertainty) or timestamp_uncertainty < 0):
            raise ValueError("invalid fusion up-vector/timestamp uncertainty")
        calibration = load_session(session)
        manifest_path = Path(calibration.provenance["session_path"])
        manifest = json.loads(manifest_path.read_text())
        profiles = {}
        for model, profile in calibration.lidars.items():
            profile = dict(profile)
            registered = manifest["laser"][model]["profile"]
            for key in ("correction_sha256", "firetimes_sha256"):
                if key in registered:
                    profile[key] = registered[key]
            profiles[model] = profile
        self._fusion = dict(session=str(manifest_path), profiles=profiles,
                            output=Path(cloud_directory or Path(runtime_dir) / "clouds").resolve(),
                            up_vector=list(up_vector), uncertainty=float(timestamp_uncertainty))
        qa = getattr(calibration, "lidar_errors", {}).get(self.selected_model, [])
        qa_note = "；测距参数待确认，点云仍可采集" if qa else ""
        local_pairs = getattr(calibration, "direct_transforms", {})
        local_cameras = [camera for camera, model in local_pairs if model == self.selected_model
                         and not calibration.measurement_errors(camera, model)]
        if qa and local_cameras:
            qa_note = "；局部测距可用（" + "、".join(local_cameras) + "），其他相机待标定"
        self.fusion_session.setText("测距登记：" + manifest_path.parent.name + qa_note
                                   + "；联合标定中切换会话不会自动更改此登记。")
        self.fusion_session.setToolTip(str(manifest_path))
        # Use the registered per-device paths and verify their fingerprints at
        # start; a topic name alone cannot establish calibration identity.
        for model, p in profiles.items():
            self._device_settings[model] = (p["device_ip"], p["host_ip"], p["port"],
                                            p["source_port"], p["correction"], p.get("firetimes", ""))
        p = profiles[self.selected_model]
        self.device_ip.setText(p["device_ip"])
        self.host_ip.setText(p["host_ip"])
        self.port.setValue(p["port"])
        self.source_port.setValue(p["source_port"])
        self.correction.setText(p["correction"])
        self.firetimes.setText(p.get("firetimes", ""))
        self._fusion_model_changed()

    def _fusion_model_changed(self, *_):
        if self._fusion:
            p = self._fusion["profiles"][self.selected_model]
            self.fusion_state.setText("完整点云桥接：待启动 · " + p["topic"])
            self.info_values["topic"].setText(p["topic"])
            self.info_values["frame_id"].setText(p["frame"])
            for label in self._topic_labels:
                text = label.text()
                for topic in ("/hesai/points", *(v["topic"] for v in self._fusion["profiles"].values())):
                    text = text.replace(topic, p["topic"])
                label.setText(text)
            self.view.set_source_label("LIVE", p["frame"])

    def show_frame(self, frame):
        super().show_frame(frame)
        if self._fusion and not self._playback_active:
            self.view.set_source_label("LIVE", self._fusion["profiles"][self.selected_model]["frame"])

    def _selected_profile(self):
        p = dict(self._fusion["profiles"][self.selected_model])
        actual = dict(device_ip=self.device_ip.text().strip(), host_ip=self.host_ip.text().strip(),
                      port=self.port.value(), source_port=self.source_port.value())
        if any(actual[k] != p[k] for k in actual):
            raise ValueError("采集网络参数与所选标定会话不一致")
        for name, widget in (("correction", self.correction), ("firetimes", self.firetimes)):
            value = widget.text().strip()
            if bool(value) != bool(p.get(name)):
                raise ValueError(name + " 与标定会话不一致")
            if value:
                path = Path(value).expanduser().resolve()
                if hashlib.sha256(path.read_bytes()).hexdigest() != p.get(name + "_sha256"):
                    raise ValueError(name + " 校正文件 SHA256 与标定会话不一致")
                p[name] = str(path)
        return p

    def start(self):
        if not self._fusion:
            if self._fixed_model is None:
                super().start()
                return
            if self._calibration_owns_lidar():
                return
            if self._playback_active or self.rosbag.active:
                self._on_rosbag_status("请先停止 rosbag 录制或回放，再启动实时采集")
                return
            model = self.selected_model
            self.controller.start(self.device_ip.text().strip(), self.host_ip.text().strip(),
                self.port.value(), self.source_port.value(), self.correction.text().strip(),
                model=model, firetimes=self.firetimes.text().strip(),
                topic=f"/calibration/{model.lower()}/points", frame_id=f"{model.lower()}_lidar",
                node_name=f"perception_gui_{model.lower()}")
            self.view.set_source_label("LIVE", f"{model.lower()}_lidar")
            return
        if self._calibration_owns_lidar():
            return
        if self.controller.active:
            return
        if self._playback_active or self.rosbag.active:
            self._on_rosbag_status("请先停止 rosbag 录制或回放，再启动实时采集")
            return
        if self.fusion_process.state() != QProcess.NotRunning:
            self._on_rosbag_status("完整点云桥接正在退出，请稍后重试")
            return
        try:
            p = self._selected_profile()
            self._fusion["output"].mkdir(parents=True, exist_ok=True)
        except (ValueError, OSError) as exc:
            self.controller.status.emit(str(exc))
            return
        self._fusion_spec = dict(token=uuid.uuid4().hex, sources={},
            code_root=str(Path(__file__).resolve().parents[2]), lidar=self.selected_model,
            profile=p, session=self._fusion["session"], start_driver=False,
            up_vector=self._fusion["up_vector"], uncertainty=self._fusion["uncertainty"],
            output=str(self._fusion["output"] / (self.selected_model + ".npz")))
        self.view.set_source_label("LIVE", p["frame"])
        self.controller.start(p["device_ip"], p["host_ip"], p["port"], p["source_port"], p["correction"],
            model=self.selected_model, firetimes=p.get("firetimes", ""), topic=p["topic"],
            frame_id=p["frame"], node_name="perception_gui_" + self.selected_model.lower())
        if self.controller.active:
            env = QProcessEnvironment.systemEnvironment()
            env.insert("PYTHONDONTWRITEBYTECODE", "1")
            env.insert("PYTHONPATH", self._fusion_spec["code_root"])
            self.fusion_process.setProcessEnvironment(env)
            self.fusion_state.setText("完整点云桥接：核验设备身份，等待完整扫描…")
            self._fusion_stop_requested = False
            self._fusion_stop_timer.stop()
            self._fusion_kill_timer.stop()
            self.fusion_process.start("/bin/bash", ["-c",
                'source /opt/ros/humble/setup.bash && exec "$1" -u -m calibration_system.perception.fusion.remote',
                "perception-gui-bridge", sys.executable])

    def _bootstrap_fusion(self):
        self.fusion_process.write((json.dumps(self._fusion_spec) + "\n").encode())
        # Stop can arrive while QProcess is still Starting.
        if not self.controller.active or self.controller.stopping:
            self._stop_fusion()
        else:
            self.fusion_timer.start()

    def _heartbeat_fusion(self):
        if self.controller.stopping:
            self._stop_fusion()
            return
        self.fusion_process.write(b"heartbeat\n")
        path = self._fusion["output"] / (self._fusion_spec["lidar"] + ".history.json")
        try:
            history = json.loads(path.read_text())
            frames = history.get("frames", [])
            if (history.get("state") == "running" and frames
                    and 0 <= time.monotonic() - frames[-1]["timestamp"] < 2):
                self.fusion_state.setText(f"完整点云桥接：{frames[-1]['point_count']:,} 点/帧 · "
                                          + self._fusion_spec["profile"]["topic"])
            else:
                self.fusion_state.setText("完整点云桥接：等待新扫描")
        except (OSError, ValueError, KeyError):
            self.fusion_state.setText("完整点云桥接：等待新扫描")

    def _read_fusion_log(self):
        text = bytes(self.fusion_process.readAllStandardOutput()).decode("utf-8", "replace")
        for line in text.splitlines():
            self.controller.log.emit("[fusion] " + line[:2000])

    def _fusion_error(self, *_):
        self.fusion_state.setText("完整点云桥接失败：" + self.fusion_process.errorString())
        self.controller.log.emit(self.fusion_state.text())

    def _fusion_finished(self, code, *_):
        self.fusion_timer.stop()
        self._fusion_stop_timer.stop()
        self._fusion_kill_timer.stop()
        self._fusion_stop_requested = False
        self.fusion_state.setText("完整点云桥接：已停止" if code == 0 else
                                  f"完整点云桥接失败（{code}），请查看日志")

    def _driver_active_changed(self, active):
        if not active:
            self._stop_fusion()

    def _stop_fusion(self):
        self.fusion_timer.stop()
        if self.fusion_process.state() == QProcess.NotRunning or self._fusion_stop_requested:
            return
        self._fusion_stop_requested = True
        if self.fusion_process.state() == QProcess.Running:
            self.fusion_process.write(b"stop\n")
            self.fusion_process.closeWriteChannel()
        # Bound close/handoff time without blocking Qt or signalling unrelated
        # ROS processes. Normally the cooperative stop finishes first.
        self._fusion_stop_timer.start(2500)

    def _terminate_fusion(self):
        if self.fusion_process.state() != QProcess.NotRunning:
            self.fusion_process.terminate()
            self._fusion_kill_timer.start(1500)

    def _calibration_owns_lidar(self):
        calibration = getattr(self.window(), "cam_lidar_page", None)
        if calibration and (calibration.lidar.active or calibration.has_running_processes()):
            self._on_rosbag_status("联合标定正在占用设备，请先停止该页采集或任务")
            return True
        return False

    def start_recording(self):
        if self._calibration_owns_lidar():
            return
        if not self._fusion:
            return super().start_recording()
        topic = self._fusion["profiles"][self.selected_model]["topic"]
        self.rosbag.start_record(self._record_output_path(), topic)

    def start_playback(self):
        if self._calibration_owns_lidar():
            return
        if self.fusion_process.state() != QProcess.NotRunning:
            self._on_rosbag_status("完整点云桥接正在退出，请稍后回放")
            return
        super().start_playback()

    def _start_playback_stream(self):
        self._stop_playback_stream()
        self.playback_stream_buffer = ""
        p = (self._fusion["profiles"][self.selected_model] if self._fusion else
             dict(topic="/hesai/points", frame="hesai_lidar"))
        topics = self._metadata_topics(Path(self.bag_path.text()) / "metadata.yaml")
        # Preserve old recordings while preferring this device's registered topic.
        topic = p["topic"] if p["topic"] in topics else "/hesai/points" if "/hesai/points" in topics else p["topic"]
        process = QProcess(self)
        self.playback_stream_process = process
        process.readyReadStandardOutput.connect(self._read_playback_stream_output)
        process.readyReadStandardError.connect(self._read_playback_stream_error)
        process.finished.connect(self._playback_stream_finished)
        env = QProcessEnvironment.systemEnvironment()
        env.insert("PYTHONPATH", str(Path(__file__).resolve().parents[2]))
        process.setProcessEnvironment(env)
        limit, size = ((2147483647, 67108864) if self.point_mode_button.isChecked() else (12000, 1048576))
        process.start("/bin/bash", ["-c", 'source "$1" && shift && exec "$@"',
            "perception-bag-preview", str(self.rosbag.setup_script), sys.executable,
            "-m", "calibration_system.radar.pointcloud_stream",
            "--topic", topic, "--max-points", str(limit), "--max-output-bytes", str(size)])
        self.view.set_source_label("PLAYBACK", p["frame"])
        self.view.set_points([])
        self.view.set_stream_state("stale")
        self.stats.setText("等待 rosbag 点云")

    def shutdown(self):
        # Stop concurrently with the native page's existing cleanup. The GUI
        # bridge runs in this one QProcess, so no additional blocking wait or
        # grandchild supervision is needed when Qt destroys it on application exit.
        self._stop_fusion()
        super().shutdown()
