"""Non-blocking rosbag2 record/play supervision for the Qt LiDAR page.

This module deliberately does not import ROS 2 Python packages.  Importing it
is therefore safe on machines that only have the GUI dependencies installed.
"""

import math
import os
import shlex
import signal
import shutil
from pathlib import Path

from PyQt5.QtCore import QObject, QProcess, QTimer, pyqtSignal


class RosbagController(QObject):
    """Own ros2 bag processes and expose truthful lifecycle signals."""

    recording = pyqtSignal(bool)
    playback = pyqtSignal(bool)
    finished = pyqtSignal(str, int)
    # Compatibility signals for callers that used the earlier draft API.
    recording_changed = pyqtSignal(bool)
    playback_changed = pyqtSignal(bool)
    status = pyqtSignal(str)
    log = pyqtSignal(str)
    record_finished = pyqtSignal(int, object)
    playback_finished = pyqtSignal(int, object)

    def __init__(
        self,
        parent=None,
        *,
        ros2_executable="ros2",
        setup_script=None,
        setsid_executable=None,
        stop_grace_ms=1500,
    ):
        super().__init__(parent)
        self.ros2_executable = str(ros2_executable)
        self.setup_script = (
            Path(setup_script).expanduser() if setup_script is not None else None)
        self.setsid_executable = (
            str(setsid_executable)
            if setsid_executable is not None
            else shutil.which("setsid"))
        self.stop_grace_ms = self._positive_timeout(stop_grace_ms)
        self.record_process = None
        self.play_process = None
        self.topic_probe = None
        self._pending_record = None
        self._record_stopping = False
        self._play_stopping = False
        self._record_finished_emitted = False
        self._play_finished_emitted = False
        self._record_kill_timer = QTimer(self)
        self._record_kill_timer.setSingleShot(True)
        self._record_kill_timer.timeout.connect(
            lambda: self._kill_process(self.record_process))
        self._play_kill_timer = QTimer(self)
        self._play_kill_timer.setSingleShot(True)
        self._play_kill_timer.timeout.connect(
            lambda: self._kill_process(self.play_process))

    @property
    def active(self):
        return self.is_recording or self.is_playing or self.topic_probe is not None

    @property
    def mode(self):
        if self.is_recording or self.topic_probe is not None:
            return "record"
        if self.is_playing:
            return "play"
        return None

    @property
    def is_recording(self):
        return self.record_process is not None and (
            self.record_process.state() != QProcess.NotRunning)

    @property
    def is_playing(self):
        return self.play_process is not None and (
            self.play_process.state() != QProcess.NotRunning)

    def record(self, output_dir, topics=None, **kwargs):
        """Start ros2 bag record; ``topics`` may be one topic or a sequence."""
        if topics is None:
            topics = kwargs.pop("topic", None)
        if topics is None:
            if kwargs.pop("all_topics", False):
                return self.start_record(output_dir, None)
            topics = ""
        if isinstance(topics, (list, tuple)):
            if len(topics) != 1:
                self._reject("record", "当前控制器一次只支持一个录制 topic")
                return False
            topics = topics[0]
        return self.start_record(output_dir, topics)

    def play(self, bag_path, *, rate=1.0, loop=False):
        """Start ros2 bag play without blocking the Qt event loop."""
        return self.start_playback(bag_path, rate=rate, loop=loop)

    def stop(self):
        """Stop whichever rosbag operation is active."""
        if self.topic_probe is not None or self.is_recording:
            return self.stop_record()
        if self.is_playing:
            return self.stop_playback()
        self._reject("unknown", "没有正在运行的 rosbag 录制或回放")
        return False

    def start_record(self, output_path, topic=None):
        """Check a topic asynchronously, then start ros2 bag record.

        When ``topic`` is ``None`` or ``"*"`` all topics are recorded with
        ``ros2 bag record -a`` and no topic probe is needed.
        """
        if self.is_recording or self.topic_probe is not None:
            self.status.emit("录制已经在进行或正在检查点云 topic")
            return False
        if self.is_playing:
            self.status.emit("当前正在回放，不能同时启动新的录制任务")
            return False
        if self._ros2_command(["bag", "record"]) is None:
            self.finished.emit("record", -1)
            return False
        topic = str(topic or "").strip()
        all_topics = topic in ("", "*")
        if not all_topics and not topic.startswith("/"):
            self.status.emit("录制 topic 必须是绝对路径，例如 /hesai/points")
            self.log.emit("录制 topic 必须是绝对路径，例如 /hesai/points")
            return False
        try:
            path = Path(output_path).expanduser().resolve()
        except (TypeError, ValueError) as exc:
            self._reject("record", f"rosbag 输出路径无效：{exc}")
            return False
        if path == path.root:
            self.status.emit("请填写 rosbag 输出目录或名称")
            self.log.emit("请填写 rosbag 输出目录或名称")
            return False
        if path.exists() and not path.is_dir():
            self._reject("record", f"录制目标不是目录：{path}")
            return False
        if path.exists() and any(path.iterdir()):
            self._reject("record", f"录制目标非空，为避免覆盖已拒绝：{path}")
            return False
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            self._reject("record", f"无法创建 rosbag 父目录：{exc}")
            return False
        if all_topics:
            return self._start_record_process(path, None)
        self._pending_record = (path, topic)
        probe = QProcess(self)
        self.topic_probe = probe
        probe.setProcessChannelMode(QProcess.MergedChannels)
        probe.finished.connect(self._topic_probe_finished)
        probe.errorOccurred.connect(
            lambda _error: self._topic_probe_error(probe))
        self.status.emit(f"正在确认真实 topic：{topic}")
        probe_command = self._ros2_command(["topic", "list"])
        if probe_command is None:
            self.topic_probe = None
            self._pending_record = None
            probe.deleteLater()
            self.finished.emit("record", -1)
            return False
        probe.start(*probe_command)
        return True

    def _topic_probe_error(self, probe):
        if probe is not self.topic_probe:
            return
        message = probe.errorString() or "ros2 topic list 启动失败"
        self.status.emit(message)
        self.log.emit(message)

    def _topic_probe_finished(self, code, _status):
        probe = self.topic_probe
        if probe is None:
            return
        self.topic_probe = None
        output = bytes(probe.readAllStandardOutput()).decode(
            "utf-8", errors="replace")
        pending = self._pending_record
        self._pending_record = None
        if code != 0:
            message = f"ros2 topic list 失败，无法确认录制源（退出码 {code}）"
            self.status.emit(message)
            self.log.emit(message)
            if output.strip():
                self.log.emit(output.strip())
            self.finished.emit("record", int(code))
            return
        if pending is None:
            return
        path, topic = pending
        topics = {line.strip() for line in output.splitlines() if line.strip()}
        if topic not in topics:
            message = f"当前 ROS 2 中不存在真实 topic：{topic}；未启动录制"
            self.status.emit(message)
            self.log.emit(message)
            self.finished.emit("record", -1)
            return
        self._start_record_process(path, topic)

    def _start_record_process(self, path, topic):
        process = QProcess(self)
        self.record_process = process
        self._record_stopping = False
        self._record_finished_emitted = False
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(self._read_record_output)
        process.finished.connect(self._record_finished)
        process.errorOccurred.connect(self._record_error)
        arguments = ["bag", "record", "-o", str(path)]
        if topic:
            arguments.append(topic)
        else:
            arguments.append("-a")
        command = self._ros2_command(arguments)
        if command is None:
            self.record_process = None
            process.deleteLater()
            self.finished.emit("record", -1)
            return False
        process.start(*command)
        self.recording.emit(True)
        self.recording_changed.emit(True)
        self.status.emit(
            f"正在录制 {topic or '全部 topic'}：{path}")
        return True

    def stop_record(self):
        if self.topic_probe is not None:
            probe = self.topic_probe
            self.topic_probe = None
            self._pending_record = None
            probe.terminate()
            probe.deleteLater()
            self.status.emit("已取消 rosbag topic 检查")
            self.log.emit("已取消 rosbag topic 检查")
            self.finished.emit("record", -1)
            return True
        process = self.record_process
        if process is None or process.state() == QProcess.NotRunning:
            return False
        self._record_stopping = True
        self.status.emit("正在停止 rosbag 录制…")
        self._terminate_process(process, self._record_kill_timer)
        return True

    def start_playback(self, bag_path, rate=1.0, loop=False):
        if self.is_playing:
            self.status.emit("回放已经在进行")
            return False
        if self.is_recording or self.topic_probe is not None:
            self.status.emit("当前正在录制，不能同时启动回放")
            return False
        command_probe = self._ros2_command(["bag", "play"])
        if command_probe is None:
            self.finished.emit("play", -1)
            return False
        try:
            path = Path(bag_path).expanduser().resolve()
        except (TypeError, ValueError) as exc:
            self._reject("play", f"rosbag 路径无效：{exc}")
            return False
        if not path.is_dir():
            self._reject("play", f"rosbag 目录不存在：{path}")
            return False
        if not (path / "metadata.yaml").is_file():
            self._reject("play", f"不是可识别的 rosbag2 目录（缺少 metadata.yaml）：{path}")
            return False
        try:
            rate = float(rate)
        except (TypeError, ValueError):
            self._reject("play", "回放速率必须是大于 0 的有限数字")
            return False
        if not math.isfinite(rate) or rate <= 0:
            self._reject("play", "回放速率必须是大于 0 的有限数字")
            return False
        arguments = ["bag", "play", str(path), "--rate", f"{rate:.4f}"]
        if loop:
            arguments.append("--loop")
        process = QProcess(self)
        self.play_process = process
        self._play_stopping = False
        self._play_finished_emitted = False
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(self._read_play_output)
        process.finished.connect(self._play_finished)
        process.errorOccurred.connect(self._play_error)
        command = self._ros2_command(arguments)
        if command is None:
            self.play_process = None
            process.deleteLater()
            self.finished.emit("play", -1)
            return False
        process.start(*command)
        self.playback.emit(True)
        self.playback_changed.emit(True)
        self.status.emit(
            f"正在回放 {path.name} · {rate:g}x"
            + (" · 循环" if loop else ""))
        return True

    def stop_playback(self):
        process = self.play_process
        if process is None or process.state() == QProcess.NotRunning:
            return False
        self._play_stopping = True
        self.status.emit("正在停止 rosbag 回放…")
        self._terminate_process(process, self._play_kill_timer)
        return True

    def _terminate_process(self, process, kill_timer):
        if process is None or process.state() == QProcess.NotRunning:
            return
        try:
            os.killpg(int(process.processId()), signal.SIGINT)
        except (ProcessLookupError, PermissionError, OSError):
            process.terminate()
        kill_timer.start(self.stop_grace_ms)

    @staticmethod
    def _kill_process(process):
        if process is None or process.state() == QProcess.NotRunning:
            return
        try:
            os.killpg(int(process.processId()), signal.SIGKILL)
        except (ProcessLookupError, PermissionError, OSError):
            process.kill()

    def _read_record_output(self):
        if self.record_process is None:
            return
        output = bytes(self.record_process.readAllStandardOutput()).decode(
            "utf-8", errors="replace")
        for line in output.splitlines():
            if line.strip():
                self.log.emit(line[:2000])

    def _read_play_output(self):
        if self.play_process is None:
            return
        output = bytes(self.play_process.readAllStandardOutput()).decode(
            "utf-8", errors="replace")
        for line in output.splitlines():
            if line.strip():
                self.log.emit(line[:2000])

    def _record_error(self, _error):
        process = self.record_process
        if process is not None:
            message = process.errorString() or "rosbag 录制进程错误"
            self.log.emit(message)
            if _error == QProcess.FailedToStart:
                self._record_finished(-1, QProcess.CrashExit)

    def _play_error(self, _error):
        process = self.play_process
        if process is not None:
            message = process.errorString() or "rosbag 回放进程错误"
            self.log.emit(message)
            if _error == QProcess.FailedToStart:
                self._play_finished(-1, QProcess.CrashExit)

    def _record_finished(self, code, status):
        if self._record_finished_emitted:
            return
        self._record_finished_emitted = True
        self._record_kill_timer.stop()
        self._read_record_output()
        self.recording.emit(False)
        self.recording_changed.emit(False)
        process = self.record_process
        self.record_process = None
        was_stopping = self._record_stopping
        self._record_stopping = False
        if was_stopping:
            self.status.emit("rosbag 录制已停止")
        elif status == QProcess.CrashExit:
            self.status.emit("rosbag 录制进程异常退出")
        else:
            self.status.emit(f"rosbag 录制已结束（退出码 {code}）")
        self.finished.emit("record", int(code))
        self.record_finished.emit(int(code), self._exit_status_text(status))
        if process is not None:
            process.deleteLater()

    def _play_finished(self, code, status):
        if self._play_finished_emitted:
            return
        self._play_finished_emitted = True
        self._play_kill_timer.stop()
        self._read_play_output()
        self.playback.emit(False)
        self.playback_changed.emit(False)
        process = self.play_process
        self.play_process = None
        was_stopping = self._play_stopping
        self._play_stopping = False
        if was_stopping:
            self.status.emit("rosbag 回放已停止")
        elif status == QProcess.CrashExit:
            self.status.emit("rosbag 回放进程异常退出")
        elif code == 0:
            self.status.emit("rosbag 回放完成")
        else:
            self.status.emit(f"rosbag 回放已结束（退出码 {code}）")
        self.finished.emit("play", int(code))
        self.playback_finished.emit(int(code), self._exit_status_text(status))
        if process is not None:
            process.deleteLater()

    def shutdown(self):
        if self.topic_probe is not None:
            probe = self.topic_probe
            probe.terminate()
            if not probe.waitForFinished(800):
                probe.kill()
                probe.waitForFinished(300)
            probe.deleteLater()
            self.topic_probe = None
        self._pending_record = None
        self.stop_record()
        self.stop_playback()
        for process, timer in (
                (self.record_process, self._record_kill_timer),
                (self.play_process, self._play_kill_timer)):
            timer.stop()
            if process is not None and process.state() != QProcess.NotRunning:
                if not process.waitForFinished(self.stop_grace_ms + 500):
                    self._kill_process(process)
                    process.waitForFinished(500)

    def _ros2_command(self, arguments):
        """Return a QProcess ``(program, arguments)`` tuple or report failure."""
        if not self.setsid_executable:
            self._report("当前环境找不到 setsid，无法建立独立 rosbag 进程组")
            return None

        if self.setup_script is not None:
            setup = self.setup_script.resolve()
            if not setup.is_file():
                self._report(f"ROS 2 setup 脚本不存在：{setup}")
                return None
            bash = shutil.which("bash") or "/bin/bash"
            if not Path(bash).is_file():
                self._report("当前环境找不到 bash，无法加载 ROS 2 setup 脚本")
                return None
            command = (
                f"source {shlex.quote(str(setup))} && "
                f"exec {shlex.join([self.ros2_executable, *arguments])}"
            )
            return str(self.setsid_executable), [bash, "-lc", command]

        executable = Path(self.ros2_executable).expanduser()
        if executable.parent != Path("."):
            if not executable.is_file() or not os.access(executable, os.X_OK):
                self._report(f"ros2 可执行文件不存在或不可执行：{executable}")
                return None
            ros2 = str(executable.resolve())
        else:
            ros2 = shutil.which(self.ros2_executable)
            if ros2 is None:
                self._report(f"未找到 ros2 命令：{self.ros2_executable}")
                return None
        return str(self.setsid_executable), [ros2, *arguments]

    def _reject(self, operation, message):
        self._report(message)
        self.finished.emit(operation, -1)
        return False

    def _report(self, message):
        self.status.emit(message)
        self.log.emit(message)

    @staticmethod
    def _positive_timeout(value):
        try:
            value = int(value)
        except (TypeError, ValueError) as exc:
            raise ValueError("stop_grace_ms 必须是正整数") from exc
        if value <= 0:
            raise ValueError("stop_grace_ms 必须是正整数")
        return value

    @staticmethod
    def _exit_status_text(status):
        return "crash" if status == QProcess.CrashExit else "normal"
