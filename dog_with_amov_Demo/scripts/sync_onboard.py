#!/usr/bin/env python3
"""Atomic cross-platform synchronizer for JueYing X30 (.106) and AMOV P450 (.50 via X30 jump)."""

import argparse
from pathlib import Path
import shlex
import sys

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from web_console import ssh_bridge as ssh


def run_uav_unit_tests(x30_host: str, x30_user: str, uav_host: str = "amov-uav"):
    test_cmd = (
        "source /opt/ros/humble/setup.bash && "
        "cd /home/amov/MrJQ_develop/p450_perception && "
        'PYTHONPATH="./runtime:.:../p450_sensor_view${PYTHONPATH:+:$PYTHONPATH}" /usr/bin/python3 -m unittest test_lio_bridge.py test_protocol_upgrade.py test_pointcloud_prep.py test_fusion_tracker.py -v'
    )
    remote = "ssh -o ConnectTimeout=6 " + shlex.quote(uav_host) + " " + shlex.quote("bash -lc " + shlex.quote(test_cmd))
    out = ssh.run(ssh.ssh(x30_host, x30_user) + [remote])
    sys.stdout.write(out.decode(errors="replace"))


def main():
    parser = argparse.ArgumentParser(description="Sync X30 dog and AMOV P450 onboard perception modules")
    parser.add_argument("--target", choices=("all", "dog", "uav"), default="all")
    parser.add_argument("--x30-host", default="192.168.1.106")
    parser.add_argument("--x30-user", default="ysc")
    parser.add_argument("--uav-host", default="amov-uav")
    parser.add_argument("--run-uav-tests", action="store_true")
    args = parser.parse_args()

    if args.target in ("all", "dog"):
        print(f"[sync] Staging & verifying X30 onboard modules -> {args.x30_user}@{args.x30_host}:{ssh.REMOTE} ...")
        ssh.sync_remote_scripts(args.x30_host, args.x30_user)
        print("[sync] X30 onboard modules synchronized OK.")

    if args.target in ("all", "uav"):
        print(
            f"[sync] Staging & verifying AMOV P450 modules via {args.x30_host} -> {args.uav_host}:{ssh.UAV_REMOTE} ..."
        )
        ssh.sync_uav_scripts(args.x30_host, args.x30_user, args.uav_host)
        print("[sync] AMOV P450 onboard modules synchronized OK.")

    if args.run_uav_tests:
        print(f"[sync] Running onboard unit tests on {args.uav_host} ...")
        run_uav_unit_tests(args.x30_host, args.x30_user, args.uav_host)
        print("[sync] Onboard unit tests PASSED.")


if __name__ == "__main__":
    main()
