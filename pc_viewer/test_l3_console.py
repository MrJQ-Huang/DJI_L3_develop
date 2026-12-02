"""Offline unit tests for pc_viewer/l3_console.py (no aircraft, SSH, or real media)."""
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from l3_console import (
    ConsoleStreamRun,
    mask_tailnet_ip,
    parse_console_args,
    parse_device_inspect_output,
    parse_remote_probe_output,
)
from l3_preview import PreviewState, parse_event


class ConsoleUnitTests(unittest.TestCase):
    def test_masks_tailnet_ip_middle_octets(self):
        self.assertEqual(mask_tailnet_ip("100.64.12.34"), "100.*.*.34")
        self.assertEqual(mask_tailnet_ip("192.168.42.130"), "192.168.42.130")

    def test_parses_remote_probe_and_detects_clock_skew_and_deployments(self):
        sample = "\n".join([
            "tegra-ubuntu",
            "up 14 minutes",
            "0.22 0.31 0.18",
            "1796199600",
            "2026-12-02 16:20:00 CST",
            "event=manifold_tailscale running=yes backend_state=Running online=true serve_9101=yes serve_9102=yes",
            "DEPLOY|/open_app/workspaces/dji/l3-dev/yolox-20261127|yes|/open_app/workspaces/dji/l3-dev/yolox-20261127/yolox_s.fp16.engine",
            "DEPLOY|/open_app/workspaces/dji/l3-dev/repair-20261117|no|",
        ])
        ok = parse_remote_probe_output(sample, local_epoch=1796199650)
        self.assertEqual(ok["hostname"], "tegra-ubuntu")
        self.assertEqual(ok["uptime"], "14 minutes")
        self.assertTrue(ok["clock_ok"])
        self.assertTrue(ok["serve_9101"])
        self.assertTrue(ok["serve_9102"])
        self.assertEqual(len(ok["deployments"]), 2)
        self.assertIn("YOLOX", ok["deployments"][0].label)
        self.assertTrue(ok["deployments"][0].fast_switch)
        self.assertIsNotNone(ok["deployments"][0].yolo_engine)

        skewed = parse_remote_probe_output(sample, local_epoch=1796199600 + 86400 * 9)
        self.assertFalse(skewed["clock_ok"])

    def test_parses_device_inspect_events(self):
        out = "\n".join([
            "event=aircraft model=M400",
            "event=aircraft_version major=19 minor=1 modify=10 debug=3",
            "event=camera_type psdk_port=1 camera_type=117 is_l3=yes code=0x0000000000000000",
            "event=camera_firmware psdk_port=1 code=0x0000000000000000 version=17.2.0.59 hex=1102003b",
            "event=video_info phase=inspect query=range code=0x0000000000000000 valid=yes count=2 sources=7,14",
            "event=video_info phase=inspect query=current code=0x0000000000000000 source=14 work_mode=0 zoom_tenths=10 recording_start=no source_write=no",
        ])
        snap = parse_device_inspect_output(out, mount=1)
        self.assertTrue(snap.aircraft_confirmed)
        self.assertEqual(snap.aircraft_firmware, "19.01.10.03")
        self.assertTrue(snap.l3_confirmed)
        self.assertEqual(snap.l3_firmware, "17.2.0.59")
        self.assertEqual(snap.current_source, 14)
        self.assertIn("二维", snap.message)

    def test_console_stream_run_switches_source_14_to_visible_when_enabling_yolo(self):
        args = parse_console_args([
            "--host", "127.0.0.1",
            "--seconds", "60",
            "--fast-switch",
            "--yolo-engine", "/tmp/yolox.engine",
        ])
        logs: list[str] = []
        with patch("l3_console.PreviewSession") as sess_cls, patch("l3_console.StreamReceiver") as rx_cls:
            session = sess_cls.return_value
            session.ready, session.finished = threading.Event(), threading.Event()
            session.ready.set()
            session.lock = threading.Lock()
            state = session.state = PreviewState(current=14, yolo_available=True)
            session.snapshot.side_effect = lambda: PreviewState(**vars(state))
            session.send.return_value = True

            rx = Mock()
            rx.latest_video.return_value = None
            rx.stats.return_value = {
                "video_frames": 5, "video_bytes": 50000,
                "decode_errors": 0, "video_superseded": 0, "video_disconnects": 0,
            }
            rx_cls.return_value.start.return_value = rx

            ctrl = ConsoleStreamRun(args, on_log=logs.append)
            ctrl.tick()
            # Clicking YOLO while on source 14 automatically requests visible light first
            self.assertTrue(ctrl.toggle_yolo())
            session.send.assert_called_once_with("visible")

            # Simulate switch ACK + fast relisten + fresh visible frame -> auto sends "yolo on"
            state.apply(parse_event("event=video_control action=switch requested=1 current=1 success=yes resubscribe=yes"))
            ctrl.tick()
            self.assertEqual(session.send.call_args.args, ("resume",))
            state.apply(parse_event("event=fast_switch phase=video_relisten"))
            ctrl.tick()
            rx.latest_video.return_value = SimpleNamespace(
                sequence=1, received_monotonic_ns=time.monotonic_ns(),
                image=SimpleNamespace(shape=(1080, 1920, 3)),
            )
            ctrl.tick()
            self.assertEqual(session.send.call_args.args, ("yolo on",))
            ctrl.stop()
            self.assertTrue(ctrl.closed)

    def test_rejects_malicious_ssh_alias(self):
        with self.assertRaises(SystemExit):
            parse_console_args(["--ssh-host=-oProxyCommand=bad"])


if __name__ == "__main__":
    unittest.main()
