#!/usr/bin/env python3
"""Unified DJI M400 + Zenmuse L3 + Manifold 3 Ground Control Console.

Displays live end-to-end link health (Ground PC -> Tailscale/4G/USB -> Manifold 3
-> M400 -> Zenmuse L3) and integrates read-only hardware inspection, zero-reencode
1080p H.264 live preview, L3 source switching (1 <-> 14), onboard YOLOX-s person
detection, live Mbps/FPS waveforms, and local frame snapshots.

Safety boundary: strictly ground-only L3 data & preview source selection. Never
invokes motor, takeoff, flight-control, gimbal, or point-cloud recording APIs.
"""
from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass, field
import json
import os
from pathlib import Path
import queue
import re
import shlex
import socket
import subprocess
import tempfile
import threading
import time
from typing import Callable

try:
    from .l3_preview import PreviewSession, PreviewState, SOURCE_NAMES, UNSUPPORTED, parse_event
    from .l3_stream import StreamReceiver
except ImportError:
    from l3_preview import PreviewSession, PreviewState, SOURCE_NAMES, UNSUPPORTED, parse_event
    from l3_stream import StreamReceiver


REPO_DIR = Path(__file__).resolve().parents[1]
DEFAULT_REMOTE_CONFIG = "/open_app/workspaces/dji/l3-dev/private/psdk.conf"
DEFAULT_REPAIR_ROOT = "/open_app/workspaces/dji/l3-dev/repair-20261117"


# ---------------------------------------------------------------------------
# Data models for link & hardware status
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class RemoteDeployment:
    label: str
    root: str
    fast_switch: bool = False
    yolo_engine: str | None = None


@dataclass
class LinkSnapshot:
    checked_at: float = 0.0
    checking: bool = False
    # Node 1: Local PC
    local_ts_running: bool = False
    local_socks5_ok: bool = False
    local_socks5_addr: str = "127.0.0.1:1055"
    usb_nic_up: bool = False
    usb_ip: str = ""
    # Node 2: Tailnet / 4G / USB transport
    peer_found: bool = False
    peer_online: bool = False
    peer_tailnet_ip: str = ""
    peer_relay: str = ""
    peer_direct: bool = False
    ping_ms: float | None = None
    active_transport: str = "未连通"  # "4G Tailscale" | "USB 有线" | "未连通"
    # Node 3: Manifold 3
    ssh_ok: bool = False
    ssh_via: str = ""
    manifold_hostname: str = ""
    manifold_uptime: str = ""
    manifold_load: str = ""
    manifold_clock: str = ""
    manifold_clock_ok: bool = True
    serve_9101: bool = False
    serve_9102: bool = False
    deployments: list[RemoteDeployment] = field(default_factory=list)
    error_hint: str = ""


@dataclass
class DeviceSnapshot:
    probing: bool = False
    probed_at: float = 0.0
    aircraft_confirmed: bool = False
    aircraft_model: str = "待探测"
    aircraft_firmware: str = "—"
    l3_confirmed: bool = False
    l3_mount: int = 1
    l3_firmware: str = "—"
    current_source: int | None = None
    supported_sources: str = "—"
    message: str = "点击「探测 M400+L3」或直接启动预览以确认硬件状态"


def mask_tailnet_ip(ip: str) -> str:
    """Mask middle octets of Tailnet IPv4 for clean UI display while keeping last octet."""
    parts = ip.strip().split(".")
    if len(parts) == 4 and parts[0] == "100":
        return f"100.*.*.{parts[3]}"
    return ip


def check_tcp_port(host: str, port: int, timeout: float = 0.4) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def detect_local_usb_nic() -> tuple[bool, str]:
    try:
        res = subprocess.run(["ip", "-4", "-br", "addr"], capture_output=True, text=True, timeout=2.0)
        for line in res.stdout.splitlines():
            if "192.168.42." in line:
                match = re.search(r"(192\.168\.42\.[0-9]+)", line)
                if match:
                    return True, match.group(1)
    except (OSError, subprocess.SubprocessError):
        pass
    return False, ""


def probe_local_tailscale(ts_cli: Path, ts_sock: Path, peer_hint: str = "manifold") -> dict:
    info = {
        "running": False,
        "peer_found": False,
        "peer_online": False,
        "peer_ip": "",
        "peer_relay": "",
        "peer_direct": False,
    }
    if not ts_cli.is_file() or not ts_sock.exists():
        return info
    try:
        res = subprocess.run(
            [str(ts_cli), f"--socket={ts_sock}", "status", "--json"],
            capture_output=True, text=True, timeout=3.0,
        )
        if res.returncode != 0:
            return info
        data = json.loads(res.stdout)
        if data.get("BackendState") == "Running":
            info["running"] = True
        for peer in (data.get("Peer") or {}).values():
            hname = (peer.get("HostName") or "").lower()
            dns_name = (peer.get("DNSName") or "").lower()
            if peer_hint.lower() in hname or peer_hint.lower() in dns_name:
                info["peer_found"] = True
                info["peer_online"] = bool(peer.get("Online"))
                ips = peer.get("TailscaleIPs") or []
                ipv4s = [ip for ip in ips if "." in ip]
                info["peer_ip"] = ipv4s[0] if ipv4s else (ips[0] if ips else "")
                info["peer_relay"] = peer.get("Relay") or ""
                cur_addr = peer.get("CurAddr") or ""
                info["peer_direct"] = bool(cur_addr)
                break
    except (OSError, subprocess.SubprocessError, ValueError):
        pass
    return info


def ping_tailscale_peer(ts_cli: Path, ts_sock: Path, target: str, timeout_s: int = 5) -> float | None:
    if not ts_cli.is_file() or not ts_sock.exists() or not target:
        return None
    try:
        res = subprocess.run(
            [str(ts_cli), f"--socket={ts_sock}", "ping", f"--timeout={timeout_s}s", "-c", "1", target],
            capture_output=True, text=True, timeout=timeout_s + 2.0,
        )
        out = (res.stdout or "") + (res.stderr or "")
        match = re.search(r"in\s+([0-9.]+)\s*(ms|s)\b", out)
        if match:
            val = float(match.group(1))
            return val * 1000.0 if match.group(2) == "s" else val
    except (OSError, subprocess.SubprocessError, ValueError):
        pass
    return None


REMOTE_PROBE_SCRIPT = r"""
set -u
hostname 2>/dev/null || echo unknown
uptime -p 2>/dev/null || uptime 2>/dev/null || echo unknown
awk '{print $1" "$2" "$3}' /proc/loadavg 2>/dev/null || echo unknown
date -u +%s 2>/dev/null || echo 0
date "+%Y-%m-%d %H:%M:%S %Z" 2>/dev/null || echo unknown
if [ -x "$HOME/.local/bin/ensure_l3_tailscale.sh" ]; then
    "$HOME/.local/bin/ensure_l3_tailscale.sh" --status 2>/dev/null || true
elif [ -x "$HOME/.local/opt/tailscale-1.104.7/tailscale" ] && [ -S "$HOME/.local/state/l3-tailscale/tailscaled.sock" ]; then
    s_out=$("$HOME/.local/opt/tailscale-1.104.7/tailscale" --socket="$HOME/.local/state/l3-tailscale/tailscaled.sock" serve status 2>/dev/null || true)
    s9101=no; s9102=no
    echo "$s_out" | grep -Fq "127.0.0.1:9101" && s9101=yes
    echo "$s_out" | grep -Fq "127.0.0.1:9102" && s9102=yes
    echo "event=manifold_tailscale running=yes serve_9101=$s9101 serve_9102=$s9102"
fi
for d in /open_app/workspaces/dji/l3-dev/yolox* /open_app/workspaces/dji/l3-dev/fast-switch* /open_app/workspaces/dji/l3-dev/repair-20261117; do
    if [ -d "$d" ] && [ -x "$d/build/l3_metadata_inspect" ] && [ -f "$d/scripts/run_l3_preview_onboard.sh" ]; then
        eng=""
        if [ -f "$d/yolox_s.fp16.engine" ]; then
            eng="$d/yolox_s.fp16.engine"
        fi
        has_fast=no
        grep -Fq -- "--fast-switch" "$d/scripts/run_l3_preview_onboard.sh" 2>/dev/null && has_fast=yes
        echo "DEPLOY|$d|$has_fast|$eng"
    fi
done
"""


def parse_remote_probe_output(stdout: str, local_epoch: float | None = None) -> dict:
    lines = [ln.strip() for ln in stdout.splitlines() if ln.strip()]
    result = {
        "hostname": lines[0] if len(lines) > 0 else "tegra-ubuntu",
        "uptime": lines[1].replace("up ", "") if len(lines) > 1 else "—",
        "load": lines[2] if len(lines) > 2 else "—",
        "clock_str": lines[4] if len(lines) > 4 else "—",
        "clock_ok": True,
        "serve_9101": False,
        "serve_9102": False,
        "deployments": [],
    }
    if len(lines) > 3:
        try:
            remote_epoch = int(lines[3])
            ref = local_epoch if local_epoch is not None else time.time()
            if remote_epoch > 0 and abs(ref - remote_epoch) > 86400 * 2:
                result["clock_ok"] = False
        except ValueError:
            pass
    seen_roots: set[str] = set()
    for ln in lines[5:]:
        if ln.startswith("event=manifold_tailscale"):
            ev = parse_event(ln)
            result["serve_9101"] = ev.get("serve_9101") == "yes"
            result["serve_9102"] = ev.get("serve_9102") == "yes"
        elif ln.startswith("DEPLOY|"):
            parts = ln.split("|")
            if len(parts) >= 4:
                root, has_fast, eng = parts[1], parts[2] == "yes", parts[3] or None
                if root in seen_roots:
                    continue
                seen_roots.add(root)
                name = Path(root).name
                if eng:
                    label = f"YOLOX + 快速切源 ({name})"
                elif has_fast:
                    label = f"快速切源版 ({name})"
                else:
                    label = f"基础稳定版 ({name})"
                result["deployments"].append(RemoteDeployment(label, root, has_fast, eng))
    return result


def parse_device_inspect_output(stdout: str, mount: int = 1) -> DeviceSnapshot:
    snap = DeviceSnapshot(probing=False, probed_at=time.time(), l3_mount=mount)
    for raw in stdout.splitlines():
        ev = parse_event(raw.strip())
        if not ev:
            continue
        kind = ev.get("event")
        if kind == "aircraft" and ev.get("model") == "M400":
            snap.aircraft_confirmed = True
            snap.aircraft_model = "Matrice 400"
        elif kind == "aircraft_version":
            snap.aircraft_firmware = (
                f"{int(ev.get('major', 0)):02d}.{int(ev.get('minor', 0)):02d}."
                f"{int(ev.get('modify', 0)):02d}.{int(ev.get('debug', 0)):02d}"
            )
        elif kind == "camera_type" and ev.get("psdk_port") == str(mount):
            if ev.get("is_l3") == "yes":
                snap.l3_confirmed = True
        elif kind == "camera_firmware" and ev.get("version"):
            snap.l3_firmware = ev["version"]
        elif kind == "video_info":
            if ev.get("query") == "range" and ev.get("sources"):
                snap.supported_sources = ev["sources"]
            elif ev.get("query") == "current" and "source" in ev:
                try:
                    snap.current_source = int(ev["source"])
                except ValueError:
                    pass
    if snap.aircraft_confirmed and snap.l3_confirmed:
        src_label = SOURCE_NAMES.get(snap.current_source, f"源 {snap.current_source}")
        snap.message = f"已就绪：M400 ({snap.aircraft_firmware}) · 挂载口 {mount} 禅思 L3 · 当前画面 {src_label}"
    elif snap.aircraft_confirmed:
        snap.message = f"已连通 M400，但挂载口 {mount} 未确认为禅思 L3"
    else:
        snap.message = "设备探测未完成，请确认飞机已上电且无其他 PSDK 进程占用"
    return snap


# ---------------------------------------------------------------------------
# USB SSH Port-Forward Helper (allows pure wired USB preview without Tailscale)
# ---------------------------------------------------------------------------

class UsbPortForward:
    """Manages an ephemeral local TCP tunnel `127.0.0.1:local_port -> 127.0.0.1:remote_port` over SSH."""

    def __init__(self, ssh_host: str, remote_port: int, identity: str | None = None):
        self.ssh_host = ssh_host
        self.remote_port = remote_port
        self.identity = identity
        self.local_port = self._pick_free_port()
        self.proc: subprocess.Popen | None = None

    @staticmethod
    def _pick_free_port() -> int:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.bind(("127.0.0.1", 0))
            return s.getsockname()[1]

    def start(self) -> int:
        cmd = [
            "ssh", "-N", "-o", "BatchMode=yes", "-o", "ExitOnForwardFailure=yes",
            "-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=5",
            "-L", f"127.0.0.1:{self.local_port}:127.0.0.1:{self.remote_port}",
        ]
        if self.identity:
            cmd += ["-i", self.identity]
        cmd.append(self.ssh_host)
        self.proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                raise OSError("SSH 端口转发退出")
            if check_tcp_port("127.0.0.1", self.local_port, 0.2):
                return self.local_port
            time.sleep(0.1)
        self.stop()
        raise OSError("SSH 端口转发超时")

    def stop(self) -> None:
        if self.proc is not None:
            if self.proc.poll() is None:
                self.proc.terminate()
                try:
                    self.proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
            self.proc = None


# ---------------------------------------------------------------------------
# Reusable Non-Exiting Preview Controller (wraps PreviewSession + StreamReceiver)
# ---------------------------------------------------------------------------

class ConsoleStreamRun:
    """Manages one bounded preview lifecycle without exiting the host UI when finished."""

    def __init__(self, args: argparse.Namespace, on_log: Callable[[str], None],
                 usb_tunnel: UsbPortForward | None = None):
        self.args = args
        self.on_log = on_log
        self.usb_tunnel = usb_tunnel
        self.session = PreviewSession(args)
        self.receiver: StreamReceiver | None = None
        self.started = time.monotonic()
        self.last_report = self.started
        self.last_status = self.started
        self.previous_bytes = 0
        self.previous_frames = 0
        self.shown = 0
        self.received_frames = 0
        self.restarts = 0
        self.recovering = False
        self.active_source: int | None = None
        self.restart_source: int | None = None
        self.fast_available = bool(args.fast_switch)
        self.fast_deadline: float | None = None
        self.resubscribes = 0
        self.relisten_target = 0
        self.switch_started: float | None = None
        self.yolo_started: float | None = None
        self.yolo_active = False
        self.auto_start_yolo = bool(args.start_yolo)
        self.auto_visible_requested = False
        self.awaiting_switch_frame = False
        self.last_frame_ns: int | None = None
        self.latest_bgr = None
        self.dimensions = "等待首帧"
        self.mbps = 0.0
        self.fps = 0.0
        self.total_bytes = 0
        self.closed = False
        self._last_logged_msg = ""

    def start(self) -> None:
        self.session.start()

    def _new_receiver(self) -> None:
        self.receiver = StreamReceiver(
            self.args.host, video_port=self.args.video_port,
            streams="video", socks5=self.args.socks5, io_timeout=10,
        ).start()
        self.shown = self.previous_bytes = self.previous_frames = 0

    def _stop_receiver(self) -> None:
        if self.receiver is not None:
            self.receiver.stop()
            st = self.receiver.stats()
            self.received_frames += st["video_frames"]
            self.total_bytes += st["video_bytes"]
            self.receiver = None

    def can_control(self, state: PreviewState) -> bool:
        return (
            not self.closed and not self.recovering and self.fast_deadline is None
            and not self.awaiting_switch_frame and self.resubscribes == state.resubscribes
            and not state.pending and not state.yolo_pending
            and self.session.ready.is_set() and not self.session.finished.is_set()
            and state.current in SOURCE_NAMES
            and time.monotonic() - self.started < self.args.seconds - 10
        )

    def can_switch(self, state: PreviewState) -> bool:
        return not self.yolo_active and self.can_control(state)

    def can_toggle_yolo(self, state: PreviewState) -> bool:
        return (
            state.yolo_available and state.current == 1 and self.can_control(state)
            and (self.yolo_active or time.monotonic() - self.started < self.args.seconds - 20)
        )

    def switch_to(self, target_source: int) -> bool:
        state = self.session.snapshot()
        if target_source not in SOURCE_NAMES or state.current == target_source:
            return False
        if self.can_switch(state):
            cmd = "visible" if target_source == 1 else "point"
            if self.session.send(cmd):
                self.switch_started = time.monotonic()
                self.on_log(f"请求切换相机源 → {SOURCE_NAMES[target_source]} (源 {target_source})")
                return True
        return False

    def toggle_source(self) -> bool:
        state = self.session.snapshot()
        if state.current not in SOURCE_NAMES:
            return False
        return self.switch_to(1 if state.current == 14 else 14)

    def toggle_yolo(self) -> bool:
        state = self.session.snapshot()
        # Convenience: if user clicks Enable YOLO while on source 14, switch to source 1 + auto-enable!
        if not self.yolo_active and state.yolo_available and state.current == 14 and self.can_switch(state):
            if self.session.send("visible"):
                self.auto_start_yolo = True
                self.auto_visible_requested = True
                self.switch_started = time.monotonic()
                self.on_log("开启 YOLO 需可见光源：正自动切到可见光广角并挂载 YOLO…")
                return True
        if self.can_toggle_yolo(state):
            cmd = "yolo off" if self.yolo_active else "yolo on"
            if self.session.send(cmd):
                self.auto_start_yolo = False
                self.yolo_started = time.monotonic()
                self.on_log("请求关闭机载 YOLO，恢复原码流…" if self.yolo_active else "请求开启机载 YOLOX-s 人员检测…")
                return True
        return False

    def _request_recovery(self, now: float, source: int | None = None, fast_failed: bool = False) -> None:
        if self.recovering or now - self.started >= self.args.seconds - (5 if fast_failed else 10):
            return
        self.recovering = True
        self.fast_deadline = None
        if fast_failed:
            self.fast_available = False
            source = source if source in SOURCE_NAMES else None
            self.on_log("同进程重订阅超时，安全回退至完整会话重连…")
        self.restart_source = source if fast_failed or source is not None else self.active_source
        self.awaiting_switch_frame = self.switch_started is not None
        self.yolo_started = None
        self._stop_receiver()
        self.session.send("stop")
        with self.session.lock:
            self.session.state.message = (
                "正在切换画面，重新订阅原始高清流…" if source is not None
                else "视频连接中断，正在重新订阅原始高清流…"
            )

    def _advance_fast_switch(self, now: float, state: PreviewState) -> None:
        if self.recovering:
            return
        if state.fast_fallback:
            self._request_recovery(now, source=state.current, fast_failed=True)
            return
        if state.resubscribes > self.resubscribes:
            self.resubscribes = state.resubscribes
            self.fast_deadline = now + 7.0
            self.relisten_target = state.relistens + 1
            self.awaiting_switch_frame = True
            self._stop_receiver()
            if not self.session.send("resume"):
                self._request_recovery(now, source=state.current, fast_failed=True)
        if self.fast_deadline is None:
            return
        if now >= self.fast_deadline:
            self._request_recovery(now, source=state.current, fast_failed=True)
        elif self.receiver is None and state.relistens >= self.relisten_target:
            self.active_source = state.current
            self._new_receiver()

    def tick(self) -> tuple[PreviewState, bool]:
        """Advance state machine; returns (snapshot, new_frame_arrived)."""
        if self.closed:
            return self.session.snapshot(), False
        now = time.monotonic()
        state = self.session.snapshot()
        if state.message and state.message != self._last_logged_msg:
            self._last_logged_msg = state.message
            self.on_log(state.message)

        self._advance_fast_switch(now, state)

        if self.session.ready.is_set() and self.receiver is None and not self.recovering and self.fast_deadline is None:
            self.active_source = state.current
            self._new_receiver()
            self.on_log("机载 TCP 视频源就绪，开始接收 H.264 码流")

        if self.receiver is not None and state.current in SOURCE_NAMES:
            if self.active_source is None:
                self.active_source = state.current
            elif state.current != self.active_source and self.fast_deadline is None:
                self._request_recovery(now, source=state.current)

        new_frame = False
        if self.receiver is not None:
            video = self.receiver.latest_video()
            stats = self.receiver.stats()
            if (video is not None and video.sequence != self.shown and not state.pending
                    and (not self.awaiting_switch_frame or state.current == self.active_source)):
                self.shown = video.sequence
                self.last_frame_ns = video.received_monotonic_ns
                self.latest_bgr = video.image
                self.dimensions = f"{video.image.shape[1]}×{video.image.shape[0]}"
                new_frame = True
                if self.awaiting_switch_frame and state.current == self.active_source and state.current in SOURCE_NAMES:
                    dur = round(time.monotonic() - self.switch_started, 2) if self.switch_started else None
                    self.fast_deadline = self.switch_started = None
                    self.awaiting_switch_frame = False
                    with self.session.lock:
                        if state.yolo_pending and state.yolo_target is not None:
                            self.yolo_active = state.yolo_target
                            self.session.state.yolo_pending = False
                            self.session.state.yolo_target = None
                            self.session.state.message = "妙算3 YOLOX-s 人员检测运行中" if self.yolo_active else "原始 H.264 回传"
                            ydur = round(now - self.yolo_started, 2) if self.yolo_started else None
                            self.on_log(f"机载 YOLO {'已开启' if self.yolo_active else '已关闭'}（耗时 {ydur}s）")
                            self.yolo_started = None
                        else:
                            self.session.state.message = "原始 H.264 回传 · 不降分辨率"
                            if dur is not None:
                                self.on_log(f"画面已切换至 {SOURCE_NAMES.get(state.current)}（首帧耗时 {dur}s）")
                # Auto-start YOLO on first fresh visible frame if requested
                if self.auto_start_yolo and time.monotonic_ns() - video.received_monotonic_ns < 2_000_000_000:
                    if state.current == 1 and self.can_toggle_yolo(self.session.snapshot()):
                        self.toggle_yolo()
                    elif state.current == 14 and not self.auto_visible_requested and self.can_switch(state):
                        if self.session.send("visible"):
                            self.auto_visible_requested = True
                            self.switch_started = now

            if now - self.last_report >= 1.0:
                elapsed = now - self.last_report
                self.mbps = max(0.0, (stats["video_bytes"] - self.previous_bytes) * 8 / elapsed / 1e6)
                self.fps = max(0.0, (stats["video_frames"] - self.previous_frames) / elapsed)
                self.previous_bytes, self.previous_frames = stats["video_bytes"], stats["video_frames"]
                self.last_report = now

            if (stats["video_disconnects"] > 0 and not state.pending and not state.yolo_pending
                    and self.fast_deadline is None and not self.session.finished.is_set()):
                self._request_recovery(now)

        if (self.switch_started is not None and not state.pending and not self.awaiting_switch_frame
                and state.current == self.active_source):
            self.switch_started = None

        if (now - self.last_status >= 3.0 and self.session.ready.is_set() and not state.pending
                and not state.yolo_pending and not self.recovering and self.fast_deadline is None):
            self.session.send("status")
            self.last_status = now

        if self.session.finished.is_set() and self.recovering and self.session.returncode == 0:
            remaining = self.args.seconds - int(now - self.started)
            if remaining >= 5:
                self.session.close()
                s_args = argparse.Namespace(**vars(self.args))
                s_args.seconds = remaining
                s_args.fast_switch = self.fast_available
                if not self.fast_available:
                    s_args.yolo_engine = None
                self.yolo_active = False
                final_src = self.session.snapshot().current
                s_args.expected_source = final_src if final_src in SOURCE_NAMES else self.restart_source
                self.session = PreviewSession(s_args)
                self.session.start()
                self.resubscribes = 0
                self.restarts += 1
                self.recovering = False
                self.on_log(f"会话重连 #{self.restarts}（剩余预算 {remaining}s）")

        if (self.session.finished.is_set() and not self.recovering) or now - self.started > self.args.seconds + 35:
            rc = self.session.returncode
            self.stop()
            if rc not in (0, None):
                self.on_log(f"机载预览进程退出（返回码 {rc}），日志保存在 {self.session.log_dir.name}")
            else:
                self.on_log("本轮预览会话已正常结束")

        return self.session.snapshot(), new_frame

    def live_totals(self) -> tuple[int, int, int, int]:
        """Returns (frames, bytes_total, decode_errors, superseded)."""
        if self.receiver is not None:
            st = self.receiver.stats()
            return (
                self.received_frames + st["video_frames"],
                self.total_bytes + st["video_bytes"],
                st["decode_errors"],
                st["video_superseded"],
            )
        return self.received_frames, self.total_bytes, 0, 0

    def frame_age_seconds(self) -> float | None:
        if self.last_frame_ns is None:
            return None
        return max(0.0, (time.monotonic_ns() - self.last_frame_ns) / 1e9)

    def remaining_seconds(self) -> int:
        return max(0, int(round(self.args.seconds - (time.monotonic() - self.started))))

    def stop(self) -> None:
        if self.closed:
            return
        self.closed = True
        self._stop_receiver()
        self.session.close()
        if self.usb_tunnel is not None:
            self.usb_tunnel.stop()
            self.usb_tunnel = None
        self.mbps = 0.0
        self.fps = 0.0


# ---------------------------------------------------------------------------
# Dark Aerospace Ground Console GUI (Tkinter Custom Canvas + Flat Cards)
# ---------------------------------------------------------------------------

PALETTE = {
    "bg": "#090d16",
    "panel": "#111827",
    "card": "#151f32",
    "border": "#24324a",
    "stage": "#060910",
    "text": "#f1f5f9",
    "muted": "#94a3b8",
    "dim": "#64748b",
    "ok": "#10b981",
    "ok_bg": "#064e3b",
    "cyan": "#38bdf8",
    "cyan_bg": "#0c4a6e",
    "violet": "#a78bfa",
    "violet_bg": "#3b0764",
    "warn": "#f59e0b",
    "warn_bg": "#451a03",
    "err": "#ef4444",
    "err_bg": "#450a0a",
    "btn": "#1e293b",
    "btn_hover": "#334155",
    "btn_primary": "#0284c7",
    "btn_primary_hover": "#0369a1",
    "btn_danger": "#dc2626",
    "btn_danger_hover": "#b91c1c",
}


class GroundConsoleApp:
    def __init__(self, cli_args: argparse.Namespace):
        import tkinter as tk
        import tkinter.font as tkfont
        from tkinter import ttk

        self.tk = tk
        self.ttk = ttk
        self.cli = cli_args
        self.ts_dir = Path(os.environ.get("L3_TAILSCALE_DIR", str(Path.home() / ".local/opt/tailscale-1.104.7")))
        self.ts_state_dir = Path(os.environ.get("L3_TAILSCALE_STATE_DIR", str(Path.home() / ".local/state/l3-tailscale")))
        self.ts_cli = self.ts_dir / "tailscale"
        self.ts_sock = self.ts_state_dir / "tailscaled.sock"

        self.link = LinkSnapshot(local_socks5_addr=cli_args.socks5 or "127.0.0.1:1055")
        self.device = DeviceSnapshot(l3_mount=cli_args.mount)
        self.deployments: list[RemoteDeployment] = [
            RemoteDeployment("基础稳定版 (repair-20261117)", cli_args.remote_root, cli_args.fast_switch, cli_args.yolo_engine)
        ]
        self.run_ctrl: ConsoleStreamRun | None = None
        self.stopping_async = False
        self.exiting = False

        self.ui_queue: queue.Queue[tuple[str, object]] = queue.Queue()
        self.mbps_history: deque[float] = deque([0.0] * 60, maxlen=60)
        self.fps_history: deque[float] = deque([0.0] * 60, maxlen=60)
        self.last_chart_tick = 0.0
        self.last_auto_probe = 0.0

        self.root = tk.Tk()
        self.root.title("DJI M400 · 禅思 L3 机载 4G 地面联调控制台")
        self.root.geometry("1440x880")
        self.root.minsize(1120, 700)
        self.root.configure(bg=PALETTE["bg"])

        fams = set(tkfont.families())
        ui_fam = next((f for f in ("Noto Sans CJK SC", "Source Han Sans CN", "WenQuanYi Micro Hei", "Ubuntu", "Sans") if f in fams), "Sans")
        mono_fam = next((f for f in ("Noto Sans Mono CJK SC", "JetBrains Mono", "DejaVu Sans Mono", "Monospace") if f in fams), "Monospace")
        self.f_title = (ui_fam, 13, "bold")
        self.f_card = (ui_fam, 10, "bold")
        self.f_body = (ui_fam, 10)
        self.f_small = (ui_fam, 9)
        self.f_metric = (mono_fam, 15, "bold")
        self.f_mono = (mono_fam, 9)

        self._configure_ttk_styles()
        self._build_layout()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close_window)
        self.root.bind("<Escape>", lambda _e: self.stop_preview_async() if self.run_ctrl else None)

        self.log_event("地面站控制台已就绪（全程地面只读/预览，严禁起飞与飞控指令）")
        self.trigger_link_check()

    def _configure_ttk_styles(self) -> None:
        style = self.ttk.Style(self.root)
        try:
            style.theme_use("clam")
        except self.tk.TclError:
            pass
        style.configure(
            "Dark.TCombobox",
            fieldbackground=PALETTE["btn"],
            background=PALETTE["btn"],
            foreground=PALETTE["text"],
            arrowcolor=PALETTE["cyan"],
            bordercolor=PALETTE["border"],
            lightcolor=PALETTE["border"],
            darkcolor=PALETTE["border"],
        )
        style.map(
            "Dark.TCombobox",
            fieldbackground=[("readonly", PALETTE["btn"]), ("disabled", PALETTE["panel"])],
            foreground=[("readonly", PALETTE["text"]), ("disabled", PALETTE["dim"])],
            selectbackground=[("readonly", PALETTE["btn"])],
            selectforeground=[("readonly", PALETTE["text"])],
        )

    def _make_btn(self, parent, text: str, command: Callable, kind: str = "default", width: int | None = None):
        bg_map = {
            "default": (PALETTE["btn"], PALETTE["btn_hover"]),
            "primary": (PALETTE["btn_primary"], PALETTE["btn_primary_hover"]),
            "danger": (PALETTE["btn_danger"], PALETTE["btn_danger_hover"]),
        }
        normal_bg, hover_bg = bg_map.get(kind, bg_map["default"])
        kw = dict(
            text=text, command=command, font=self.f_body,
            bg=normal_bg, fg=PALETTE["text"],
            activebackground=hover_bg, activeforeground=PALETTE["text"],
            disabledforeground=PALETTE["dim"],
            relief="flat", bd=0, padx=10, pady=6, cursor="hand2",
            highlightthickness=1, highlightbackground=PALETTE["border"],
        )
        if width is not None:
            kw["width"] = width
        btn = self.tk.Button(parent, **kw)
        btn._normal_bg = normal_bg  # type: ignore[attr-defined]
        btn._hover_bg = hover_bg    # type: ignore[attr-defined]
        btn.bind("<Enter>", lambda _e: btn.configure(bg=btn._hover_bg) if str(btn["state"]) == "normal" else None)
        btn.bind("<Leave>", lambda _e: btn.configure(bg=btn._normal_bg) if str(btn["state"]) == "normal" else None)
        return btn

    def _make_card(self, parent, title: str):
        outer = self.tk.Frame(parent, bg=PALETTE["card"], highlightthickness=1, highlightbackground=PALETTE["border"], padx=12, pady=10)
        outer.pack(fill="x", pady=(0, 10))
        hdr = self.tk.Frame(outer, bg=PALETTE["card"])
        hdr.pack(fill="x", pady=(0, 6))
        self.tk.Label(hdr, text=title, font=self.f_card, fg=PALETTE["cyan"], bg=PALETTE["card"]).pack(side="left")
        return outer, hdr

    def _build_layout(self) -> None:
        tk = self.tk

        # 1. Top Header + 5-Node Topology Bar
        top_frame = tk.Frame(self.root, bg=PALETTE["panel"], highlightthickness=1, highlightbackground=PALETTE["border"])
        top_frame.pack(fill="x", padx=12, pady=(10, 8))

        title_row = tk.Frame(top_frame, bg=PALETTE["panel"], padx=14, pady=6)
        title_row.pack(fill="x")
        tk.Label(
            title_row, text="DJI M400 + 禅思 L3 + 妙算 3  |  空地 4G 链路与实时预览控制台",
            font=self.f_title, fg=PALETTE["text"], bg=PALETTE["panel"],
        ).pack(side="left")
        self.safety_badge = tk.Label(
            title_row, text=" ● 地面安全模式 · 严禁起飞 / 零飞控指令 ",
            font=self.f_small, fg=PALETTE["ok"], bg=PALETTE["ok_bg"], padx=8, pady=2,
        )
        self.safety_badge.pack(side="right")
        self.overall_badge = tk.Label(
            title_row, text=" 正在检测全链路状态… ",
            font=self.f_small, fg=PALETTE["warn"], bg=PALETTE["warn_bg"], padx=8, pady=2,
        )
        self.overall_badge.pack(side="right", padx=(0, 8))

        self.topo_canvas = tk.Canvas(top_frame, height=86, bg=PALETTE["panel"], highlightthickness=0)
        self.topo_canvas.pack(fill="x", padx=10, pady=(0, 8))
        self.topo_canvas.bind("<Configure>", lambda _e: self._draw_topology())

        # 2. Main Body: Left Video + Telemetry, Right Control Sidebar
        body = tk.Frame(self.root, bg=PALETTE["bg"])
        body.pack(fill="both", expand=True, padx=12, pady=(0, 10))

        sidebar = tk.Frame(body, bg=PALETTE["bg"], width=375)
        sidebar.pack(side="right", fill="y", padx=(10, 0))
        sidebar.pack_propagate(False)

        left_col = tk.Frame(body, bg=PALETTE["bg"])
        left_col.pack(side="left", fill="both", expand=True)

        # Video Stage
        stage_wrap = tk.Frame(left_col, bg=PALETTE["stage"], highlightthickness=1, highlightbackground=PALETTE["border"])
        stage_wrap.pack(fill="both", expand=True)
        self.video_canvas = tk.Canvas(stage_wrap, bg=PALETTE["stage"], highlightthickness=0)
        self.video_canvas.pack(fill="both", expand=True)
        self.video_image_id = self.video_canvas.create_image(0, 0, anchor="center")
        self.video_overlay_id = self.video_canvas.create_text(
            0, 0, anchor="center", justify="center", fill=PALETTE["muted"], font=self.f_body, text="",
        )
        self.hud_pill_bg = self.video_canvas.create_rectangle(14, 14, 290, 42, fill="#0f172a", outline=PALETTE["border"], width=1)
        self.hud_pill_text = self.video_canvas.create_text(24, 28, anchor="w", fill=PALETTE["text"], font=self.f_small, text="● 待命 · 尚未启动视频流")
        self.video_canvas.bind("<Configure>", lambda _e: self._recenter_stage())

        # Bottom Telemetry + Dual Sparkline Bar
        telem = tk.Frame(left_col, bg=PALETTE["panel"], height=106, highlightthickness=1, highlightbackground=PALETTE["border"])
        telem.pack(fill="x", pady=(8, 0))
        telem.pack_propagate(False)

        metrics_grid = tk.Frame(telem, bg=PALETTE["panel"], padx=12, pady=8)
        metrics_grid.pack(side="left", fill="y")

        self.var_mbps = tk.StringVar(value="0.0 Mbps")
        self.var_fps = tk.StringVar(value="0.0 fps")
        self.var_frames = tk.StringVar(value="0 帧 (0.0 MB)")
        self.var_fresh = tk.StringVar(value="—")
        self.var_remain = tk.StringVar(value="待命")

        for col, (title, var, color) in enumerate((
            ("实时接收码率", self.var_mbps, PALETTE["cyan"]),
            ("实时解码帧率", self.var_fps, PALETTE["violet"]),
            ("累计解码数据", self.var_frames, PALETTE["text"]),
            ("末帧新鲜度", self.var_fresh, PALETTE["ok"]),
            ("会话剩余时长", self.var_remain, PALETTE["warn"]),
        )):
            cell = tk.Frame(metrics_grid, bg=PALETTE["panel"], padx=10)
            cell.grid(row=0, column=col, sticky="ns")
            tk.Label(cell, text=title, font=self.f_small, fg=PALETTE["muted"], bg=PALETTE["panel"]).pack(anchor="w")
            lbl = tk.Label(cell, textvariable=var, font=self.f_metric, fg=color, bg=PALETTE["panel"])
            lbl.pack(anchor="w", pady=(4, 0))
            if title == "末帧新鲜度":
                self.lbl_fresh = lbl

        self.spark_canvas = tk.Canvas(telem, bg=PALETTE["panel"], highlightthickness=0)
        self.spark_canvas.pack(side="right", fill="both", expand=True, padx=10, pady=8)
        self.spark_canvas.bind("<Configure>", lambda _e: self._draw_sparklines())

        # ---------------- Right Sidebar Cards ----------------
        # Card 1: Connection & Read-Only Device Probe
        c1, h1 = self._make_card(sidebar, "1. 链路通道与只读设备自检")
        self.var_route = tk.StringVar(value="自动优选 (USB/4G)")
        r_row = tk.Frame(c1, bg=PALETTE["card"])
        r_row.pack(fill="x", pady=(0, 6))
        tk.Label(r_row, text="连接路径：", font=self.f_small, fg=PALETTE["muted"], bg=PALETTE["card"]).pack(side="left")
        self.cmb_route = self.ttk.Combobox(
            r_row, textvariable=self.var_route, state="readonly", style="Dark.TCombobox",
            values=("自动优选 (USB/4G)", "纯 4G 无线 (l3-manifold)", "有线调参口 (l3-manifold-usb)"),
        )
        self.cmb_route.pack(side="right", fill="x", expand=True)

        b1_row = tk.Frame(c1, bg=PALETTE["card"])
        b1_row.pack(fill="x", pady=(2, 4))
        self.btn_check_link = self._make_btn(b1_row, "↻ 刷新链路状态", self.trigger_link_check)
        self.btn_check_link.pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.btn_probe_dev = self._make_btn(b1_row, "🔍 探测 M400 + L3", self.trigger_device_probe)
        self.btn_probe_dev.pack(side="right", fill="x", expand=True, padx=(4, 0))

        self.btn_start_local_ts = self._make_btn(c1, "⚡ 一键拉起本机 Tailscale 守护", self.trigger_start_local_tailscale, kind="primary")
        self.var_dev_summary = tk.StringVar(value=self.device.message)
        tk.Label(c1, textvariable=self.var_dev_summary, font=self.f_small, fg=PALETTE["muted"], bg=PALETTE["card"], wraplength=340, justify="left").pack(fill="x", pady=(4, 0))

        # Card 2: Preview Session Control
        c2, _ = self._make_card(sidebar, "2. 机载 PSDK 高清视频预览")
        d_row = tk.Frame(c2, bg=PALETTE["card"])
        d_row.pack(fill="x", pady=(0, 6))
        tk.Label(d_row, text="机载版本：", font=self.f_small, fg=PALETTE["muted"], bg=PALETTE["card"]).pack(side="left")
        self.var_deploy = tk.StringVar(value=self.deployments[0].label)
        self.cmb_deploy = self.ttk.Combobox(
            d_row, textvariable=self.var_deploy, state="readonly", style="Dark.TCombobox",
            values=[d.label for d in self.deployments],
        )
        self.cmb_deploy.pack(side="right", fill="x", expand=True)
        self.cmb_deploy.bind("<<ComboboxSelected>>", self._on_deploy_selected)

        opt_row = tk.Frame(c2, bg=PALETTE["card"])
        opt_row.pack(fill="x", pady=(0, 8))
        tk.Label(opt_row, text="单轮时长：", font=self.f_small, fg=PALETTE["muted"], bg=PALETTE["card"]).pack(side="left")
        self.var_seconds = tk.StringVar(value=str(self.cli.seconds))
        self.cmb_seconds = self.ttk.Combobox(
            opt_row, textvariable=self.var_seconds, width=7, state="readonly", style="Dark.TCombobox",
            values=("60", "120", "180", "300"),
        )
        self.cmb_seconds.pack(side="left", padx=(4, 10))
        self.var_fast_switch = tk.BooleanVar(value=bool(self.cli.fast_switch))
        self.chk_fast = tk.Checkbutton(
            opt_row, text="同进程快切 (~3.2s)", variable=self.var_fast_switch,
            font=self.f_small, fg=PALETTE["text"], bg=PALETTE["card"],
            selectcolor=PALETTE["btn"], activebackground=PALETTE["card"], activeforeground=PALETTE["text"],
            highlightthickness=0,
        )
        self.chk_fast.pack(side="left")

        act_row = tk.Frame(c2, bg=PALETTE["card"])
        act_row.pack(fill="x")
        self.btn_stream = self._make_btn(act_row, "▶ 启动高清实时预览", self.toggle_stream, kind="primary")
        self.btn_stream.pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.btn_snap = self._make_btn(act_row, "📷 抓拍原图", self.save_snapshot)
        self.btn_snap.pack(side="right")
        self.btn_snap.configure(state="disabled")

        # Card 3: Source Switch & Onboard YOLOX
        c3, _ = self._make_card(sidebar, "3. 相机源切换与机载 AI 检测")
        src_row = tk.Frame(c3, bg=PALETTE["card"])
        src_row.pack(fill="x", pady=(0, 8))
        self.btn_src_vis = self._make_btn(src_row, "可见光广角 (源 1)", lambda: self._switch_source(1))
        self.btn_src_vis.pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.btn_src_pt = self._make_btn(src_row, "二维点云画面 (源 14)", lambda: self._switch_source(14))
        self.btn_src_pt.pack(side="right", fill="x", expand=True, padx=(4, 0))
        self.btn_src_vis.configure(state="disabled")
        self.btn_src_pt.configure(state="disabled")

        yolo_row = tk.Frame(c3, bg=PALETTE["card"])
        yolo_row.pack(fill="x", pady=(0, 6))
        tk.Label(yolo_row, text="YOLO 编码码率：", font=self.f_small, fg=PALETTE["muted"], bg=PALETTE["card"]).pack(side="left")
        self.var_yolo_mbps = tk.StringVar(value="4 Mbps")
        self.cmb_yolo_mbps = self.ttk.Combobox(
            yolo_row, textvariable=self.var_yolo_mbps, width=8, state="readonly", style="Dark.TCombobox",
            values=("2 Mbps", "4 Mbps", "6 Mbps", "8 Mbps"),
        )
        self.cmb_yolo_mbps.pack(side="left", padx=(4, 8))
        self.var_auto_yolo = tk.BooleanVar(value=bool(self.cli.start_yolo))
        tk.Checkbutton(
            yolo_row, text="开流即启", variable=self.var_auto_yolo,
            font=self.f_small, fg=PALETTE["text"], bg=PALETTE["card"],
            selectcolor=PALETTE["btn"], activebackground=PALETTE["card"], activeforeground=PALETTE["text"],
            highlightthickness=0,
        ).pack(side="left")

        self.btn_yolo = self._make_btn(c3, "🤖 开启机载 YOLOX 人员检测", self._toggle_yolo)
        self.btn_yolo.pack(fill="x")
        self.btn_yolo.configure(state="disabled")
        self.var_status_msg = tk.StringVar(value="待命：原码流回传不重新编码、不降分辨率")
        tk.Label(c3, textvariable=self.var_status_msg, font=self.f_small, fg=PALETTE["cyan"], bg=PALETTE["card"], wraplength=340, justify="left").pack(fill="x", pady=(6, 0))

        # Card 4: Live Event Log
        c4 = tk.Frame(sidebar, bg=PALETTE["card"], highlightthickness=1, highlightbackground=PALETTE["border"], padx=12, pady=8)
        c4.pack(fill="both", expand=True)
        tk.Label(c4, text="4. 实时链路与控制事件日志", font=self.f_card, fg=PALETTE["cyan"], bg=PALETTE["card"]).pack(anchor="w", pady=(0, 4))
        self.log_text = tk.Text(
            c4, bg="#0b1120", fg=PALETTE["muted"], font=self.f_mono,
            relief="flat", bd=0, wrap="word", state="disabled", highlightthickness=0,
        )
        self.log_text.pack(fill="both", expand=True)

        self._update_idle_overlay()
        self._draw_topology()
        self._draw_sparklines()

    # -----------------------------------------------------------------------
    # Logging & Custom Drawing
    # -----------------------------------------------------------------------

    def log_event(self, message: str) -> None:
        stamp = time.strftime("%H:%M:%S")
        safe = re.sub(r"\b100\.[0-9]+\.[0-9]+\.([0-9]+)\b", r"100.*.*.\1", message)
        self.log_text.configure(state="normal")
        self.log_text.insert("end", f"[{stamp}] {safe}\n")
        lines = int(self.log_text.index("end-1c").split(".")[0])
        if lines > 200:
            self.log_text.delete("1.0", f"{lines - 200}.0")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def _draw_topology(self) -> None:
        c = self.topo_canvas
        c.delete("all")
        w = max(c.winfo_width(), 960)
        h = max(c.winfo_height(), 82)
        pad_x = 14
        gap = 38
        box_w = max(140, (w - 2 * pad_x - 4 * gap) / 5)
        box_h = 68
        y0 = (h - box_h) / 2

        lk = self.link
        dv = self.device
        stream_state = self.run_ctrl.session.snapshot() if self.run_ctrl else None

        # Node 1: Ground PC
        n1_ok = lk.local_ts_running or lk.usb_nic_up
        n1_color = PALETTE["ok"] if n1_ok else PALETTE["err"]
        n1_l1 = f"Tailscale: {'运行中 (:1055)' if lk.local_ts_running else '未运行'}"
        n1_l2 = f"USB 调参口: {lk.usb_ip}" if lk.usb_nic_up else "USB 调参口: 未接线"

        # Node 2: Tunnel / Link
        if lk.ssh_ok and lk.ssh_via == "usb":
            n2_color = PALETTE["ok"]
            n2_l1 = "有线 RNDIS 直连"
            n2_l2 = "192.168.42.130 · <1 ms"
        elif lk.peer_online:
            n2_color = PALETTE["ok"]
            mode = "UDP 直连" if lk.peer_direct else f"DERP({lk.peer_relay or 'relay'})"
            n2_l1 = f"4G 在线 · {mode}"
            rtt = f"{lk.ping_ms:.0f} ms" if lk.ping_ms is not None else "已握手"
            n2_l2 = f"{mask_tailnet_ip(lk.peer_tailnet_ip)} · {rtt}"
        elif lk.checking:
            n2_color = PALETTE["warn"]
            n2_l1 = "正在探测链路…"
            n2_l2 = "请稍候"
        else:
            n2_color = PALETTE["err"]
            n2_l1 = "机载节点离线"
            n2_l2 = "等待飞机上电 / 4G 驻网"

        # Node 3: Manifold 3
        if lk.ssh_ok:
            n3_color = PALETTE["ok"] if lk.manifold_clock_ok else PALETTE["warn"]
            n3_l1 = f"SSH 已通 · up {lk.manifold_uptime[:12]}"
            srv = "Serve 9101/9102 就绪" if (lk.serve_9101 and lk.serve_9102) else "USB 本地转发就绪"
            n3_l2 = srv if lk.manifold_clock_ok else "⚠ 机载时钟偏差 (请连遥控器)"
        else:
            n3_color = PALETTE["dim"] if lk.checking else PALETTE["err"]
            n3_l1 = "SSH 未连通"
            n3_l2 = lk.error_hint[:20] if lk.error_hint else "等待网络可达"

        # Node 4: M400
        streaming_ok = bool(self.run_ctrl and self.run_ctrl.session.ready.is_set())
        if streaming_ok or dv.aircraft_confirmed:
            n4_color = PALETTE["ok"]
            n4_l1 = "Matrice 400 (已确认)"
            n4_l2 = f"固件: {dv.aircraft_firmware}" if dv.aircraft_firmware != "—" else "PSDK 会话已连接"
        elif dv.probing:
            n4_color = PALETTE["warn"]
            n4_l1 = "正在读取飞控信息…"
            n4_l2 = "纯只读查询中"
        else:
            n4_color = PALETTE["dim"]
            n4_l1 = "M400 平台 (待自检)"
            n4_l2 = "启动预览或点探测确认"

        # Node 5: Zenmuse L3
        live_src = stream_state.current if (stream_state and stream_state.current in SOURCE_NAMES) else dv.current_source
        if streaming_ok or dv.l3_confirmed:
            n5_color = PALETTE["cyan"] if streaming_ok else PALETTE["ok"]
            n5_l1 = f"禅思 L3 (挂载口 {dv.l3_mount})"
            n5_l2 = f"源: {SOURCE_NAMES.get(live_src, '读取中…')}"
        else:
            n5_color = PALETTE["dim"]
            n5_l1 = f"禅思 L3 (挂载口 {dv.l3_mount})"
            n5_l2 = "精确类型 117 校验"

        nodes = [
            ("本机地面站 PC", n1_l1, n1_l2, n1_color),
            ("空地传输链路", n2_l1, n2_l2, n2_color),
            ("机载妙算 3 (E2)", n3_l1, n3_l2, n3_color),
            ("DJI M400 机身", n4_l1, n4_l2, n4_color),
            ("禅思 L3 激光负载", n5_l1, n5_l2, n5_color),
        ]

        for idx, (title, line1, line2, color) in enumerate(nodes):
            x0 = pad_x + idx * (box_w + gap)
            x1 = x0 + box_w
            c.create_rectangle(x0, y0, x1, y0 + box_h, fill=PALETTE["card"], outline=color, width=1.5)
            c.create_oval(x0 + 10, y0 + 10, x0 + 20, y0 + 20, fill=color, outline="")
            c.create_text(x0 + 26, y0 + 15, anchor="w", text=title, fill=PALETTE["text"], font=self.f_card)
            c.create_text(x0 + 12, y0 + 36, anchor="w", text=line1, fill=PALETTE["text"], font=self.f_small)
            c.create_text(x0 + 12, y0 + 54, anchor="w", text=line2, fill=PALETTE["muted"], font=self.f_small)

            if idx < len(nodes) - 1:
                next_color = nodes[idx + 1][3]
                arrow_color = PALETTE["ok"] if (color in (PALETTE["ok"], PALETTE["cyan"]) and next_color in (PALETTE["ok"], PALETTE["cyan"])) else PALETTE["border"]
                ax0 = x1 + 4
                ax1 = x1 + gap - 4
                ay = y0 + box_h / 2
                c.create_line(ax0, ay, ax1, ay, fill=arrow_color, width=2.5, arrow="last")

    def _draw_sparklines(self) -> None:
        c = self.spark_canvas
        c.delete("all")
        w = max(c.winfo_width(), 220)
        h = max(c.winfo_height(), 72)
        pad_l, pad_r, pad_t, pad_b = 8, 8, 20, 10
        pw = max(20, w - pad_l - pad_r)
        ph = max(20, h - pad_t - pad_b)

        c.create_rectangle(0, 0, w - 1, h - 1, fill="#0b1120", outline=PALETTE["border"])
        max_mbps = max(max(self.mbps_history, default=1.0), 5.0)
        max_fps = max(max(self.fps_history, default=1.0), 30.0)
        c.create_text(10, 10, anchor="w", text=f"▬ 码率曲线 (峰值 {max_mbps:.1f} Mbps)", fill=PALETTE["cyan"], font=self.f_small)
        c.create_text(w - 10, 10, anchor="e", text=f"▬ 帧率曲线 (参考 {max_fps:.0f} fps)", fill=PALETTE["violet"], font=self.f_small)

        # Grid line
        mid_y = pad_t + ph / 2
        c.create_line(pad_l, mid_y, pad_l + pw, mid_y, fill="#1e293b", dash=(3, 3))

        for series, scale, color in (
            (self.mbps_history, max_mbps, PALETTE["cyan"]),
            (self.fps_history, max_fps, PALETTE["violet"]),
        ):
            pts: list[float] = []
            n = len(series)
            for i, val in enumerate(series):
                x = pad_l + (i / max(1, n - 1)) * pw
                y = pad_t + ph - min(1.0, max(0.0, val / scale)) * ph
                pts.extend((x, y))
            if len(pts) >= 4:
                c.create_line(*pts, fill=color, width=2, smooth=True)

    def _recenter_stage(self) -> None:
        cw = max(self.video_canvas.winfo_width(), 1)
        ch = max(self.video_canvas.winfo_height(), 1)
        self.video_canvas.coords(self.video_image_id, cw // 2, ch // 2)
        self.video_canvas.coords(self.video_overlay_id, cw // 2, ch // 2)
        if self.run_ctrl and self.run_ctrl.latest_bgr is not None:
            self._render_bgr_frame(self.run_ctrl.latest_bgr)

    def _update_idle_overlay(self) -> None:
        if self.run_ctrl is not None and self.run_ctrl.latest_bgr is not None:
            self.video_canvas.itemconfigure(self.video_overlay_id, text="")
            return
        if self.run_ctrl is not None:
            msg = self.run_ctrl.session.snapshot().message
            self.video_canvas.itemconfigure(
                self.video_overlay_id,
                text=f"正在建立机载高清视频链路…\n\n{msg}\n\n（原始 H.264 直传 · 收到首个 IDR 关键帧后立即上屏）",
            )
        else:
            route_ok = "机载 SSH 已就绪，可直接点击右侧「▶ 启动高清实时预览」" if self.link.ssh_ok else "等待机载 4G Tailscale 或 USB 调试线连通…"
            self.video_canvas.itemconfigure(
                self.video_overlay_id,
                text=(
                    "DJI M400 + 禅思 L3  实时高清预览视窗\n\n"
                    f"{route_ok}\n\n"
                    "支持：可见光广角 (源 1) ⇄ 二维点云画面 (源 14) 切换  ·  机载 TensorRT YOLOX-s 人员检测"
                ),
            )

    def _render_bgr_frame(self, bgr_image) -> None:
        import cv2
        height, width = bgr_image.shape[:2]
        cw = max(self.video_canvas.winfo_width(), 1)
        ch = max(self.video_canvas.winfo_height(), 1)
        factor = min(cw / width, ch / height, 1.0)
        rgb = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2RGB)
        if factor < 1.0:
            rgb = cv2.resize(rgb, (max(1, int(width * factor)), max(1, int(height * factor))))
        h, w = rgb.shape[:2]
        self._photo = self.tk.PhotoImage(data=f"P6\n{w} {h}\n255\n".encode() + rgb.tobytes(), format="PPM")
        self.video_canvas.itemconfigure(self.video_image_id, image=self._photo)
        self.video_canvas.coords(self.video_image_id, cw // 2, ch // 2)
        self.video_canvas.itemconfigure(self.video_overlay_id, text="")

    def _set_hud_pill(self, text: str, border_color: str) -> None:
        self.video_canvas.itemconfigure(self.hud_pill_text, text=text)
        bbox = self.video_canvas.bbox(self.hud_pill_text)
        if bbox:
            self.video_canvas.coords(self.hud_pill_bg, 14, 14, bbox[2] + 14, 42)
        self.video_canvas.itemconfigure(self.hud_pill_bg, outline=border_color)

    # -----------------------------------------------------------------------
    # Background Probes (Link Check, Local Tailscale Start, Device Inspect)
    # -----------------------------------------------------------------------

    def _selected_route_mode(self) -> str:
        val = self.var_route.get()
        if "有线" in val:
            return "usb"
        if "4G" in val:
            return "4g"
        return "auto"

    def _selected_deployment(self) -> RemoteDeployment:
        target = self.var_deploy.get()
        for d in self.deployments:
            if d.label == target:
                return d
        return self.deployments[0]

    def _on_deploy_selected(self, _event=None) -> None:
        dep = self._selected_deployment()
        self.var_fast_switch.set(dep.fast_switch or dep.yolo_engine is not None)

    def trigger_link_check(self) -> None:
        if self.link.checking:
            return
        self.link.checking = True
        self.last_auto_probe = time.monotonic()
        self.btn_check_link.configure(state="disabled", text="正在检测…")
        self._draw_topology()
        mode = self._selected_route_mode()
        threading.Thread(target=self._worker_link_check, args=(mode,), daemon=True).start()

    def _worker_link_check(self, route_mode: str) -> None:
        snap = LinkSnapshot(checked_at=time.time(), checking=False, local_socks5_addr=self.cli.socks5 or "127.0.0.1:1055")
        snap.usb_nic_up, snap.usb_ip = detect_local_usb_nic()
        ts = probe_local_tailscale(self.ts_cli, self.ts_sock)
        snap.local_ts_running = ts["running"]
        snap.peer_found = ts["peer_found"]
        snap.peer_online = ts["peer_online"]
        snap.peer_tailnet_ip = self.cli.host or ts["peer_ip"]
        snap.peer_relay = ts["peer_relay"]
        snap.peer_direct = ts["peer_direct"]

        if snap.local_socks5_addr:
            try:
                shost, sport = snap.local_socks5_addr.rsplit(":", 1)
                snap.local_socks5_ok = check_tcp_port(shost, int(sport), 0.3)
            except ValueError:
                snap.local_socks5_ok = False

        # Choose SSH probe target(s)
        candidates: list[tuple[str, str]] = []
        if route_mode == "usb":
            candidates.append(("usb", self.cli.usb_ssh_host))
        elif route_mode == "4g":
            candidates.append(("4g", self.cli.ssh_host))
        else:
            if snap.usb_nic_up:
                candidates.append(("usb", self.cli.usb_ssh_host))
            candidates.append(("4g", self.cli.ssh_host))

        if snap.peer_online and any(k == "4g" for k, _ in candidates):
            target_ping = snap.peer_tailnet_ip or self.cli.ssh_host
            snap.ping_ms = ping_tailscale_peer(self.ts_cli, self.ts_sock, target_ping, timeout_s=5)

        for kind, ssh_target in candidates:
            if kind == "4g" and not snap.local_ts_running:
                snap.error_hint = "本机 Tailscale 未启动"
                continue
            if kind == "4g" and not snap.peer_online and snap.peer_found:
                snap.error_hint = "机载 Tailscale 离线"
                continue
            cmd = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10"]
            if self.cli.identity:
                cmd += ["-i", self.cli.identity]
            cmd += [ssh_target, "bash -s"]
            try:
                res = subprocess.run(cmd, input=REMOTE_PROBE_SCRIPT, capture_output=True, text=True, timeout=14.0)
                if res.returncode == 0:
                    parsed = parse_remote_probe_output(res.stdout)
                    snap.ssh_ok = True
                    snap.ssh_via = kind
                    snap.active_transport = "USB 有线" if kind == "usb" else "4G Tailscale"
                    snap.manifold_hostname = parsed["hostname"]
                    snap.manifold_uptime = parsed["uptime"]
                    snap.manifold_load = parsed["load"]
                    snap.manifold_clock = parsed["clock_str"]
                    snap.manifold_clock_ok = parsed["clock_ok"]
                    snap.serve_9101 = parsed["serve_9101"]
                    snap.serve_9102 = parsed["serve_9102"]
                    snap.deployments = parsed["deployments"]
                    snap.error_hint = ""
                    break
                snap.error_hint = f"{ssh_target} 连接超时/拒绝"
            except subprocess.TimeoutExpired:
                snap.error_hint = f"{ssh_target} SSH 握手超时"
            except OSError as exc:
                snap.error_hint = type(exc).__name__

        self.ui_queue.put(("link_checked", snap))

    def trigger_start_local_tailscale(self) -> None:
        script = REPO_DIR / "scripts" / "ensure_local_tailscale.sh"
        if not script.is_file():
            self.log_event("未找到 scripts/ensure_local_tailscale.sh")
            return
        self.btn_start_local_ts.configure(state="disabled", text="正在启动本机 Tailscale…")
        threading.Thread(target=self._worker_start_local_ts, args=(script,), daemon=True).start()

    def _worker_start_local_ts(self, script: Path) -> None:
        try:
            res = subprocess.run(["bash", str(script)], capture_output=True, text=True, timeout=15.0)
            ok = res.returncode == 0
            msg = "本机 Tailscale 已拉起就绪" if ok else f"拉起失败：{(res.stderr or res.stdout).strip()[:80]}"
        except (OSError, subprocess.SubprocessError) as exc:
            ok = False
            msg = f"拉起异常：{type(exc).__name__}"
        self.ui_queue.put(("local_ts_started", (ok, msg)))

    def trigger_device_probe(self) -> None:
        if self.run_ctrl is not None or self.device.probing:
            return
        if not self.link.ssh_ok:
            self.log_event("尚未连通妙算 3 SSH，请先检查链路状态")
            return
        self.device.probing = True
        self.btn_probe_dev.configure(state="disabled", text="正在探测…")
        self._draw_topology()
        dep = self._selected_deployment()
        ssh_target = self.cli.usb_ssh_host if self.link.ssh_via == "usb" else self.cli.ssh_host
        threading.Thread(
            target=self._worker_device_probe,
            args=(ssh_target, dep.root, self.cli.remote_config, self.cli.mount),
            daemon=True,
        ).start()

    def _worker_device_probe(self, ssh_target: str, remote_root: str, remote_cfg: str, mount: int) -> None:
        if ssh_target == self.cli.ssh_host and self.link.peer_tailnet_ip:
            ping_tailscale_peer(self.ts_cli, self.ts_sock, self.link.peer_tailnet_ip, timeout_s=4)
        bin_path = f"{remote_root}/build/l3_metadata_inspect"
        remote_script = (
            "set -euo pipefail; umask 077; "
            "d=$(mktemp -d /tmp/l3-ui-inspect-XXXXXX); trap 'rm -rf \"$d\"' EXIT; cd \"$d\"; "
            f"timeout --signal=TERM --kill-after=3s 22s {shlex.quote(bin_path)} "
            f"--config {shlex.quote(remote_cfg)} --video-info --mount {int(mount)}"
        )
        cmd = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=12"]
        if self.cli.identity:
            cmd += ["-i", self.cli.identity]
        cmd += [ssh_target, remote_script]
        try:
            res = subprocess.run(cmd, capture_output=True, text=True, timeout=28.0)
            snap = parse_device_inspect_output(res.stdout + "\n" + res.stderr, mount=mount)
        except subprocess.TimeoutExpired:
            snap = DeviceSnapshot(probing=False, l3_mount=mount, message="设备只读探测超时（28s）")
        except OSError as exc:
            snap = DeviceSnapshot(probing=False, l3_mount=mount, message=f"探测失败：{type(exc).__name__}")
        self.ui_queue.put(("device_probed", snap))

    # -----------------------------------------------------------------------
    # Stream Lifecycle & Controls
    # -----------------------------------------------------------------------

    def toggle_stream(self) -> None:
        if self.run_ctrl is not None:
            self.stop_preview_async()
        else:
            self.start_preview()

    def start_preview(self) -> None:
        if self.run_ctrl is not None or self.stopping_async or self.device.probing:
            return
        route_mode = self._selected_route_mode()
        use_usb = (route_mode == "usb") or (route_mode == "auto" and self.link.ssh_via == "usb")
        dep = self._selected_deployment()
        seconds = int(self.var_seconds.get())
        yolo_bps = int(self.var_yolo_mbps.get().split()[0]) * 1_000_000
        auto_yolo = bool(self.var_auto_yolo.get()) and dep.yolo_engine is not None
        fast_sw = bool(self.var_fast_switch.get()) or dep.yolo_engine is not None

        usb_tunnel: UsbPortForward | None = None
        if use_usb:
            ssh_host = self.cli.usb_ssh_host
            try:
                usb_tunnel = UsbPortForward(ssh_host, self.cli.video_port, self.cli.identity)
                local_vport = usb_tunnel.start()
            except OSError as exc:
                self.log_event(f"有线端口转发建立失败：{exc}")
                return
            stream_host = "127.0.0.1"
            socks5 = None
            recv_vport = local_vport
        else:
            ssh_host = self.cli.ssh_host
            stream_host = self.cli.host or self.link.peer_tailnet_ip
            if not stream_host:
                self.log_event("未获取到妙算 Tailnet 地址，请先点「刷新链路状态」或确认 Tailscale 在线")
                return
            socks5 = self.cli.socks5
            recv_vport = self.cli.video_port
            # Warm up idle DERP path gently in background so SSH starts promptly
            threading.Thread(
                target=ping_tailscale_peer,
                args=(self.ts_cli, self.ts_sock, stream_host, 4),
                daemon=True,
            ).start()

        # PreviewSession uses args.video_port on the remote Manifold side, while StreamReceiver
        # connects to recv_vport locally (identical on 4G Serve; tunnel port on USB).
        run_args = argparse.Namespace(
            host=stream_host,
            ssh_host=ssh_host,
            identity=self.cli.identity,
            socks5=socks5,
            remote_root=dep.root,
            remote_config=self.cli.remote_config,
            seconds=seconds,
            mount=self.cli.mount,
            video_port=self.cli.video_port,
            expected_source=None,
            fast_switch=fast_sw,
            yolo_engine=dep.yolo_engine,
            yolo_bitrate=yolo_bps,
            start_yolo=auto_yolo,
            no_display=False,
        )
        self.run_ctrl = ConsoleStreamRun(run_args, on_log=self.log_event, usb_tunnel=usb_tunnel)
        if usb_tunnel is not None:
            # Override receiver target port to local SSH forward while remote script keeps 9102
            orig_remote_port = self.cli.video_port
            def _usb_new_receiver(ctrl=self.run_ctrl, lport=recv_vport):
                ctrl.receiver = StreamReceiver(
                    "127.0.0.1", video_port=lport, streams="video", socks5=None, io_timeout=10,
                ).start()
                ctrl.shown = ctrl.previous_bytes = ctrl.previous_frames = 0
            self.run_ctrl._new_receiver = _usb_new_receiver  # type: ignore[method-assign]
            run_args.video_port = orig_remote_port

        self.log_event(f"启动高清预览（通道: {'USB 有线' if use_usb else '4G Tailscale'} · 部署: {Path(dep.root).name} · {seconds}s）")
        self.run_ctrl.start()
        self.btn_stream.configure(text="■ 停止预览 (Esc)", bg=PALETTE["btn_danger"], activebackground=PALETTE["btn_danger_hover"])
        self.btn_stream._normal_bg = PALETTE["btn_danger"]        # type: ignore[attr-defined]
        self.btn_stream._hover_bg = PALETTE["btn_danger_hover"]   # type: ignore[attr-defined]
        self.btn_probe_dev.configure(state="disabled")
        self._update_idle_overlay()
        self._draw_topology()

    def stop_preview_async(self) -> None:
        if self.run_ctrl is None or self.stopping_async:
            return
        ctrl = self.run_ctrl
        self.stopping_async = True
        self.btn_stream.configure(state="disabled", text="正在安全停止…")
        self.log_event("正在停止预览并等待机载 PSDK 清理释放…")

        def _stopper():
            ctrl.stop()
            self.ui_queue.put(("stream_stopped", None))

        threading.Thread(target=_stopper, daemon=True).start()

    def _switch_source(self, source_id: int) -> None:
        if self.run_ctrl is not None:
            self.run_ctrl.switch_to(source_id)

    def _toggle_yolo(self) -> None:
        if self.run_ctrl is not None:
            self.run_ctrl.toggle_yolo()

    def save_snapshot(self) -> None:
        if self.run_ctrl is None or self.run_ctrl.latest_bgr is None:
            return
        import cv2
        snap_dir = REPO_DIR / ".validation" / "snapshots"
        snap_dir.mkdir(parents=True, exist_ok=True, mode=0o700)
        fname = snap_dir / f"l3-frame-{time.strftime('%Y%m%d-%H%M%S')}.png"
        if cv2.imwrite(str(fname), self.run_ctrl.latest_bgr):
            os.chmod(fname, 0o600)
            self.log_event(f"已保存 1920×1080 原始帧快照 → .validation/snapshots/{fname.name}")

    # -----------------------------------------------------------------------
    # Main UI Tick Loop
    # -----------------------------------------------------------------------

    def _drain_ui_queue(self) -> None:
        while True:
            try:
                kind, payload = self.ui_queue.get_nowait()
            except queue.Empty:
                break
            if kind == "link_checked":
                snap: LinkSnapshot = payload  # type: ignore[assignment]
                self.link = snap
                self.btn_check_link.configure(state="normal", text="↻ 刷新链路状态")
                if not snap.local_ts_running and not snap.usb_nic_up:
                    self.btn_start_local_ts.pack(fill="x", pady=(4, 2))
                    self.btn_start_local_ts.configure(state="normal", text="⚡ 一键拉起本机 Tailscale 守护")
                else:
                    self.btn_start_local_ts.pack_forget()

                if snap.deployments:
                    self.deployments = snap.deployments
                    labels = [d.label for d in self.deployments]
                    self.cmb_deploy.configure(values=labels)
                    if self.var_deploy.get() not in labels:
                        self.var_deploy.set(labels[0])
                        self._on_deploy_selected()

                if snap.ssh_ok:
                    self.overall_badge.configure(
                        text=f" ● 链路畅通 ({snap.active_transport}) ",
                        fg=PALETTE["ok"], bg=PALETTE["ok_bg"],
                    )
                    self.log_event(
                        f"链路就绪：{snap.active_transport} · 妙算 up {snap.manifold_uptime} · "
                        f"发现 {len(snap.deployments)} 套机载构建"
                    )
                else:
                    self.overall_badge.configure(
                        text=f" ● 妙算未连通 ({snap.error_hint or '离线'}) ",
                        fg=PALETTE["err"], bg=PALETTE["err_bg"],
                    )
                if self.run_ctrl is None and not self.device.probing:
                    self.btn_probe_dev.configure(state="normal" if snap.ssh_ok else "disabled", text="🔍 探测 M400 + L3")
                self._update_idle_overlay()
                self._draw_topology()

            elif kind == "local_ts_started":
                ok, msg = payload  # type: ignore[misc]
                self.log_event(msg)
                self.btn_start_local_ts.configure(state="normal", text="⚡ 一键拉起本机 Tailscale 守护")
                if ok:
                    self.trigger_link_check()

            elif kind == "device_probed":
                dsnap: DeviceSnapshot = payload  # type: ignore[assignment]
                self.device = dsnap
                self.var_dev_summary.set(dsnap.message)
                self.btn_probe_dev.configure(state="normal" if self.link.ssh_ok else "disabled", text="🔍 探测 M400 + L3")
                self.log_event(dsnap.message)
                self._draw_topology()

            elif kind == "stream_stopped":
                self.stopping_async = False
                self._on_stream_ended()

    def _on_stream_ended(self) -> None:
        self.run_ctrl = None
        self.btn_stream.configure(
            state="normal", text="▶ 启动高清实时预览",
            bg=PALETTE["btn_primary"], activebackground=PALETTE["btn_primary_hover"],
        )
        self.btn_stream._normal_bg = PALETTE["btn_primary"]        # type: ignore[attr-defined]
        self.btn_stream._hover_bg = PALETTE["btn_primary_hover"]   # type: ignore[attr-defined]
        self.btn_src_vis.configure(state="disabled")
        self.btn_src_pt.configure(state="disabled")
        self.btn_yolo.configure(state="disabled", text="🤖 开启机载 YOLOX 人员检测")
        self.btn_probe_dev.configure(state="normal" if self.link.ssh_ok else "disabled")
        self.var_mbps.set("0.0 Mbps")
        self.var_fps.set("0.0 fps")
        self.var_remain.set("已停止")
        self.var_status_msg.set("预览已停止 · 链路保持待命，可随时再次启动")
        self._set_hud_pill("● 已停止 · 保留末帧画面", PALETTE["border"])
        self._update_idle_overlay()
        self._draw_topology()

    def _ui_tick(self) -> None:
        if self.exiting:
            return
        self._drain_ui_queue()
        now = time.monotonic()

        if self.run_ctrl is not None and not self.stopping_async:
            state, got_frame = self.run_ctrl.tick()
            if self.run_ctrl.closed:
                self._on_stream_ended()
            else:
                if got_frame and self.run_ctrl.latest_bgr is not None:
                    self._render_bgr_frame(self.run_ctrl.latest_bgr)
                    self.btn_snap.configure(state="normal")
                    if state.current in SOURCE_NAMES:
                        self.device.current_source = state.current
                        self.device.aircraft_confirmed = True
                        self.device.l3_confirmed = True

                # Update source & YOLO buttons
                can_sw = self.run_ctrl.can_switch(state)
                self.btn_src_vis.configure(
                    state="normal" if (can_sw and state.current != 1) else "disabled",
                    text="● 可见光广角 (当前)" if state.current == 1 else "切到可见光 (源 1)",
                )
                self.btn_src_pt.configure(
                    state="normal" if (can_sw and state.current != 14) else "disabled",
                    text="● 二维点云画面 (当前)" if state.current == 14 else "切到点云画面 (源 14)",
                )

                dep = self._selected_deployment()
                can_yolo = self.run_ctrl.can_toggle_yolo(state) or (
                    not self.run_ctrl.yolo_active and state.yolo_available and state.current == 14 and can_sw
                )
                if dep.yolo_engine is None:
                    self.btn_yolo.configure(state="disabled", text="🤖 当前机载版本不含 YOLO 引擎")
                else:
                    self.btn_yolo.configure(
                        state="normal" if can_yolo else "disabled",
                        text="■ 关闭机载 YOLO (恢复原画)" if self.run_ctrl.yolo_active else "🤖 开启机载 YOLOX 人员检测",
                    )

                # Update HUD & metrics
                src_name = SOURCE_NAMES.get(state.current, "读取源中…")
                switching = state.pending or self.run_ctrl.awaiting_switch_frame or self.run_ctrl.recovering
                if switching:
                    self._set_hud_pill(f"◐ 正在切换画面 · 保留末帧 ({src_name})", PALETTE["warn"])
                elif self.run_ctrl.yolo_active:
                    self._set_hud_pill(f"● LIVE · 机载 YOLOX 人员检测 · {self.run_ctrl.dimensions}", PALETTE["violet"])
                elif self.run_ctrl.latest_bgr is not None:
                    self._set_hud_pill(f"● LIVE · {src_name} · {self.run_ctrl.dimensions} 原码流", PALETTE["ok"])
                else:
                    self._set_hud_pill("◐ 正在连接机载视频流…", PALETTE["cyan"])

                self.var_status_msg.set(state.message)
                frames, btotal, derr, _sup = self.run_ctrl.live_totals()
                self.var_mbps.set(f"{self.run_ctrl.mbps:.1f} Mbps")
                self.var_fps.set(f"{self.run_ctrl.fps:.1f} fps")
                self.var_frames.set(f"{frames} 帧 ({btotal / 1e6:.1f} MB)")
                age = self.run_ctrl.frame_age_seconds()
                if age is None:
                    self.var_fresh.set("等待首帧")
                    self.lbl_fresh.configure(fg=PALETTE["muted"])
                else:
                    self.var_fresh.set(f"{age:.2f} s")
                    self.lbl_fresh.configure(fg=PALETTE["warn"] if age > 2.0 else PALETTE["ok"])
                self.var_remain.set(f"{self.run_ctrl.remaining_seconds()} s")

        # Update rolling 1Hz waveform history
        if now - self.last_chart_tick >= 1.0:
            self.last_chart_tick = now
            self.mbps_history.append(self.run_ctrl.mbps if self.run_ctrl else 0.0)
            self.fps_history.append(self.run_ctrl.fps if self.run_ctrl else 0.0)
            self._draw_sparklines()
            if self.run_ctrl is not None:
                self._draw_topology()

        # Gentle periodic background link check every 25s when idle
        if self.run_ctrl is None and not self.link.checking and not self.device.probing and now - self.last_auto_probe >= 25.0:
            self.trigger_link_check()

        self.root.after(40, self._ui_tick)

    def on_close_window(self) -> None:
        if self.exiting:
            return
        self.exiting = True
        if self.run_ctrl is not None:
            self.run_ctrl.stop()
            self.run_ctrl = None
        self.root.destroy()

    def run(self) -> int:
        self.root.after(40, self._ui_tick)
        self.root.mainloop()
        return 0


def parse_console_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="DJI M400 + Zenmuse L3 Ground Control Console")
    parser.add_argument("--host", default="", help="Optional Manifold Tailnet IP override (auto-detected by default)")
    parser.add_argument("--ssh-host", default="l3-manifold", help="4G/Tailnet SSH alias (default: l3-manifold)")
    parser.add_argument("--usb-ssh-host", default="l3-manifold-usb", help="USB SSH alias (default: l3-manifold-usb)")
    parser.add_argument("--identity", help="Optional SSH private key path")
    parser.add_argument("--socks5", default="127.0.0.1:1055", help="Local Tailscale SOCKS5 proxy (empty for direct)")
    parser.add_argument("--remote-root", default=DEFAULT_REPAIR_ROOT)
    parser.add_argument("--remote-config", default=DEFAULT_REMOTE_CONFIG)
    parser.add_argument("--seconds", type=int, default=300, choices=(60, 120, 180, 300))
    parser.add_argument("--mount", type=int, default=1, choices=(1, 2, 3))
    parser.add_argument("--video-port", type=int, default=9102)
    parser.add_argument("--fast-switch", action="store_true")
    parser.add_argument("--yolo-engine", help="Optional explicit Manifold YOLOX TensorRT engine path")
    parser.add_argument("--start-yolo", action="store_true")
    args = parser.parse_args(argv)
    if args.ssh_host.startswith("-") or args.usb_ssh_host.startswith("-"):
        parser.error("invalid SSH host alias")
    args.socks5 = args.socks5 or None
    return args


def main(argv=None) -> int:
    os.umask(0o077)
    args = parse_console_args(argv)
    return GroundConsoleApp(args).run()


if __name__ == "__main__":
    raise SystemExit(main())
