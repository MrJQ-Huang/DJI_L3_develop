#!/usr/bin/env python3
"""Command-line utility for listing, pulling, and unpacking dual-end X30 + P450 datasets.

Examples:
  python dog_with_amov_Demo/scripts/dataset_tool.py list
  python dog_with_amov_Demo/scripts/dataset_tool.py pull --session latest --out-dir ./datasets --unpack-bin
  python dog_with_amov_Demo/scripts/dataset_tool.py unpack --dir ./datasets/20261219_183000_exp01
"""

import argparse
import json
from pathlib import Path
import sys

DEMO_ROOT = Path(__file__).resolve().parents[1]
if str(DEMO_ROOT) not in sys.path:
    sys.path.insert(0, str(DEMO_ROOT))

from web_console import ssh_bridge as ssh


def cmd_list(args):
    sessions = ssh.list_remote_datasets(args.host, args.user, uav_host=args.uav_alias)
    if args.json:
        print(json.dumps(sessions, indent=2, ensure_ascii=False))
        return 0
    if not sessions:
        print("远端暂无已录制的双端采集会话。")
        return 0
    print("%-32s  %-10s  %-10s  %-10s" % ("SESSION_ID", "DOG_FRAMES", "UAV_FRAMES", "TOTAL_MB"))
    print("-" * 70)
    for s in sessions:
        print(
            "%-32s  %-10d  %-10d  %-10.2f"
            % (s["session_id"], s["dog_frames"], s["uav_frames"], s["total_mb"])
        )
    return 0


def cmd_pull(args):
    session_id = args.session
    if session_id == "latest":
        sessions = ssh.list_remote_datasets(args.host, args.user, uav_host=args.uav_alias)
        if not sessions:
            print("错误: 远端没有可拉取的采集会话。", file=sys.stderr)
            return 1
        session_id = sessions[0]["session_id"]
        print("自动选中最新会话: %s" % session_id)

    def _progress(label, nbytes):
        print("  [%s] %.2f MB" % (label, nbytes / (1024 * 1024)), flush=True)

    res = ssh.pull_dataset_session(
        args.host,
        args.user,
        session_id=session_id,
        target_dir=args.out_dir,
        unpack_bin=args.unpack_bin,
        uav_host=args.uav_alias,
        progress_cb=_progress,
    )
    print(json.dumps(res, indent=2, ensure_ascii=False))
    return 0


def cmd_unpack(args):
    sdir = Path(args.dir).expanduser().resolve()
    if not sdir.is_dir():
        print("错误: 会话目录不存在: %s" % sdir, file=sys.stderr)
        return 1
    counts = ssh.unpack_session_clouds(sdir)
    print(json.dumps({"session_dir": str(sdir), "unpacked": counts}, indent=2, ensure_ascii=False))
    return 0


def main():
    p = argparse.ArgumentParser(description="X30 + AMOV P450 双端无损数据集拉取与解包工具")
    p.add_argument("--host", default="192.168.1.106", help="X30 机器狗 IP (默认 192.168.1.106)")
    p.add_argument("--user", default="ysc", help="X30 SSH 用户名 (默认 ysc)")
    p.add_argument("--uav-alias", default="amov-uav", help="X30 上的无人机 SSH 别名 (默认 amov-uav)")

    sub = p.add_subparsers(dest="subcmd", required=True)
    p_list = sub.add_parser("list", help="列出双端 SSD 上的历史采集会话")
    p_list.add_argument("--json", action="store_true", help="以 JSON 输出")
    p_list.set_defaults(func=cmd_list)

    p_pull = sub.add_parser("pull", help="拉取指定会话到自定义本地目录")
    p_pull.add_argument("--session", default="latest", help="会话 ID 或 latest")
    p_pull.add_argument("--out-dir", default="./datasets", help="本地保存根目录 (默认 ./datasets)")
    p_pull.add_argument("--unpack-bin", action="store_true", help="拉取后自动解包为标准 float32 .bin 点云")
    p_pull.set_defaults(func=cmd_pull)

    p_unp = sub.add_parser("unpack", help="将本地已拉取会话中的 .tbin.lz4 解包为标准 .bin")
    p_unp.add_argument("--dir", required=True, help="本地单个会话文件夹路径")
    p_unp.set_defaults(func=cmd_unpack)

    args = p.parse_args()
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
