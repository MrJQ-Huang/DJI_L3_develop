"""Own only this page's worker; keep SDK and ROS imports out of Qt."""
import ipaddress
import json
from pathlib import Path
from PyQt5.QtCore import QObject, QProcess, QTimer, pyqtSignal

DRIVER_ROOT = Path(__file__).resolve().parents[2] / "drivers" / "hesai_at128"
START_SCRIPT = DRIVER_ROOT / "scripts" / "start.sh"
BRIDGE_BINARY = DRIVER_ROOT / "build" / "at128_bridge"


class LidarController(QObject):
    MAX_PREVIEW_LINE = 4 * 1024 * 1024

    frame = pyqtSignal(dict)
    status = pyqtSignal(str)
    active_changed = pyqtSignal(bool)
    log = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.MergedChannels)
        self.process.readyReadStandardOutput.connect(self._read)
        self.process.finished.connect(self._finished)
        self.process.errorOccurred.connect(self._error)
        self.buffer = ""
        self.active = False
        self.stopping = False
        self.received = False
        self.kill_timer = QTimer(self)
        self.kill_timer.setSingleShot(True)
        self.kill_timer.timeout.connect(self.process.kill)
        self.watchdog = QTimer(self)
        self.watchdog.setSingleShot(True)
        self.watchdog.timeout.connect(self._stale)

    def start(self, device_ip, host_ip, port, source_port, correction):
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
            if not BRIDGE_BINARY.is_file():
                raise ValueError("驱动尚未编译，请运行 drivers/hesai_at128/scripts/build.sh")
            if not START_SCRIPT.is_file():
                raise ValueError("AT128 启动脚本不存在，请检查 drivers/hesai_at128")
        except (ValueError, OSError) as exc:
            self.status.emit(str(exc))
            return
        self.buffer = ""
        self.received = False
        self.stopping = False
        self.active = True
        self.active_changed.emit(True)
        self.status.emit("正在启动 AT128 采集，等待点云…")
        self.process.start("/bin/bash", [str(START_SCRIPT),
                                       device_ip, host_ip, str(port), str(correction_path),
                                       str(source_port)])
        self.watchdog.start(15000)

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

    def _stale(self):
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
            self.status.emit("激光雷达采集中")
            self.frame.emit(latest)

    def _finished(self, code, _exit_status):
        self.kill_timer.stop()
        self.watchdog.stop()
        self.active = False
        self.active_changed.emit(False)
        self.frame.emit({"points": [], "stale": True})
        if self.stopping:
            self.status.emit("激光雷达采集已停止")
        elif code == 73:
            self.status.emit("已有另一窗口正在采集此激光雷达，请先在该窗口停止")
        else:
            self.status.emit(f"激光雷达采集已退出（代码 {code}），请查看下方日志")

    def _error(self, error):
        self.log.emit(self.process.errorString())
        if error == QProcess.FailedToStart:
            self._finished(-1, QProcess.CrashExit)
