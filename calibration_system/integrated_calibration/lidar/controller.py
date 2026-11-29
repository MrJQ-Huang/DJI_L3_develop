"""Own only this page's worker; keep SDK and ROS imports out of Qt."""
import ipaddress
import json
from pathlib import Path
from PyQt5.QtCore import QObject, QProcess, QProcessEnvironment, QTimer, pyqtSignal
from .preview_transport import PreviewReceiver

DRIVER_ROOT = Path(__file__).resolve().parents[1] / "drivers" / "hesai_at128"
START_SCRIPT = DRIVER_ROOT / "scripts" / "start.sh"
BRIDGE_BINARY = DRIVER_ROOT / "build" / "at128_bridge"


class LidarController(QObject):
    MAX_PREVIEW_LINE = 64 * 1024 * 1024

    frame = pyqtSignal(dict)
    status = pyqtSignal(str)
    active_changed = pyqtSignal(bool)
    log = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.MergedChannels)
        self.process.readyReadStandardOutput.connect(self._read)
        self.process.started.connect(self._send_display_mode)
        self.process.finished.connect(self._finished)
        self.process.errorOccurred.connect(self._error)
        self.buffer = ""
        self.active = False
        self.stopping = False
        self.received = False
        self._stream_online = False
        self.display_all = False
        self.preview_receiver = None
        self.preview_timer = QTimer(self)
        self.preview_timer.setInterval(30)
        self.preview_timer.timeout.connect(self._poll_preview)
        self.kill_timer = QTimer(self)
        self.kill_timer.setSingleShot(True)
        self.kill_timer.timeout.connect(self.process.kill)
        self.watchdog = QTimer(self)
        self.watchdog.setSingleShot(True)
        self.watchdog.timeout.connect(self._stale)

    def set_display_all(self, enabled):
        self.display_all = bool(enabled)
        self._send_display_mode()

    def _send_display_mode(self):
        if self.process.state() == QProcess.Running and not self.stopping:
            self.process.write(b"A" if self.display_all else b"P")

    def start(self, device_ip, host_ip, port, source_port, correction,
              *, model="AT128", firetimes="", topic=None, frame_id=None, node_name=None):
        if self.active:
            return
        try:
            try:
                ipaddress.IPv4Address(device_ip)
            except ValueError as exc:
                raise ValueError(f"设备 IP 无效：{device_ip}") from exc
            try:
                ipaddress.IPv4Address(host_ip)
            except ValueError as exc:
                raise ValueError(f"本机 IP 无效：{host_ip}") from exc
            if not 1 <= int(port) <= 65535:
                raise ValueError("UDP 端口必须为 1–65535")
            if int(source_port) != 0 and not 1024 <= int(source_port) <= 65535:
                raise ValueError("点云源端口必须为 0 或 1024–65535")
            correction_path = Path(correction).expanduser().resolve()
            if not correction_path.is_file():
                raise ValueError("请指定此雷达对应的角度校正文件")
            if model not in ("AT128", "QT128"):
                raise ValueError("不支持的激光雷达型号")
            firetimes_path = Path(firetimes).expanduser().resolve() if firetimes else None
            if (model == "QT128" or firetimes_path) and not (
                    firetimes_path and firetimes_path.is_file()):
                raise ValueError("请指定此雷达对应的发射时间校正文件")
            if not BRIDGE_BINARY.is_file():
                raise ValueError("驱动尚未编译，请运行 drivers/hesai_at128/scripts/build.sh")
            if not START_SCRIPT.is_file():
                raise ValueError("Hesai 启动脚本不存在，请检查 drivers/hesai_at128")
            self._close_preview()
            self.preview_receiver = PreviewReceiver()
        except (ValueError, OSError) as exc:
            self.status.emit(str(exc))
            return
        self.buffer = ""
        self.received = False
        self._stream_online = False
        self.stopping = False
        self.active = True
        self.active_changed.emit(True)
        self.status.emit(f"正在启动 {model} 采集，等待点云…")
        environment = QProcessEnvironment.systemEnvironment()
        environment.insert("AT128_DISPLAY_MODE", "all" if self.display_all else "preview")
        environment.insert("HESAI_MODEL", model)
        if topic:
            environment.insert("AT128_POINTCLOUD_TOPIC", topic)
        if frame_id:
            environment.insert("HESAI_FRAME_ID", frame_id)
        if node_name:
            environment.insert("HESAI_NODE_NAME", node_name)
        environment.insert("HESAI_FIRETIMES", str(firetimes_path) if firetimes_path else "")
        environment.insert("HESAI_PREVIEW_SOCKET", self.preview_receiver.path)
        self.process.setProcessEnvironment(environment)
        self.process.start("/bin/bash", [str(START_SCRIPT),
                                       device_ip, host_ip, str(port), str(correction_path),
                                       str(source_port)])
        self.watchdog.start(15000)
        self.preview_timer.start()

    def _poll_preview(self):
        if self.preview_receiver is None or self.stopping or not self.active:
            return
        latest = self.preview_receiver.take_latest()
        if latest is not None:
            self.received = True
            self.watchdog.start(3000)
            self._mark_stream_online()
            self.frame.emit(latest)

    def _mark_stream_online(self):
        if not self._stream_online:
            self._stream_online = True
            self.status.emit("激光雷达采集中")

    def _close_preview(self):
        self.preview_timer.stop()
        if self.preview_receiver is not None:
            self.preview_receiver.close()
            self.preview_receiver = None

    def stop(self):
        if not self.active or self.stopping:
            return
        self.stopping = True
        self.watchdog.stop()
        self.status.emit("正在停止激光雷达采集…")
        self.process.terminate()
        self.kill_timer.start(1500)

    def shutdown(self):
        self.stop()
        if self.process.state() != QProcess.NotRunning:
            if not self.process.waitForFinished(1700):
                self.process.kill()
                self.process.waitForFinished(500)
        self._close_preview()

    def _stale(self):
        self._stream_online = False
        if self.received:
            self.status.emit("点云已中断：请检查激光雷达供电、网线和 UDP 端口")
            self.frame.emit({"points": [], "stale": True})
        else:
            self.log.emit("启动超时，正在终止此页启动的采集进程")
            self.stop()

    def _read(self):
        self.buffer += bytes(self.process.readAllStandardOutput()).decode("utf-8", "replace")
        lines = self.buffer.split("\n")
        self.buffer = lines.pop()[-self.MAX_PREVIEW_LINE:]
        latest = None
        for line in lines:
            if line.startswith("AT128_JSON "):
                try:
                    item = json.loads(line[len("AT128_JSON "):])
                    if not isinstance(item, dict) or not isinstance(item.get("points"), list):
                        continue
                    latest = item
                except (ValueError, TypeError):
                    continue
            elif line.strip():
                self.log.emit(line[:2000])
        if latest is not None and not self.stopping:
            self.received = True
            self.watchdog.start(3000)
            self._mark_stream_online()
            self.frame.emit(latest)

    def _finished(self, code, _exit_status):
        self._close_preview()
        self.kill_timer.stop()
        self.watchdog.stop()
        was_stopping = self.stopping
        self.stopping = False
        self.active = False
        self._stream_online = False
        self.active_changed.emit(False)
        self.frame.emit({"points": [], "stale": True})
        if was_stopping:
            self.status.emit("激光雷达采集已停止")
        elif code == 73:
            self.status.emit("已有另一窗口正在采集此激光雷达，请先在该窗口停止")
        else:
            self.status.emit(f"激光雷达采集已退出（代码 {code}），请查看下方日志")

    def _error(self, error):
        self.log.emit(self.process.errorString())
        if error == QProcess.FailedToStart:
            self._finished(-1, QProcess.CrashExit)
