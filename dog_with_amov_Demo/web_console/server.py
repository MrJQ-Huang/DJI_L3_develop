import argparse
import asyncio
import contextlib
import ipaddress
import subprocess
from . import ssh_bridge as ssh, ws_proto as ws
from .dataset_player import DatasetPlayer, discover_local_sessions, is_session_dir
from .demo_sim import Demo
from dog_perception.wire_stream import validate_control


async def worker(fn, *args):
    return await asyncio.get_running_loop().run_in_executor(None, fn, *args)


class Console:
    def __init__(self, host, replay_dir=""):
        self.host = host
        self.user = "ysc"
        self.clients = set()
        self.mode = "auto"
        self.tcp = None
        self.message = ""
        self.proc = self.source = self.demo = self.player = None
        self.replay_dir = replay_dir
        self.busy = asyncio.Lock()
        self.pull_task = None
        self.pull_status = dict(state="idle", session_id="", output_dir="", message="", bytes=0)

    def status(self):
        return dict(
            mode=self.mode,
            x30_host=self.host,
            win_to_x30_tcp_ms=self.tcp,
            message=self.message,
            clients=len(self.clients),
            pull_status=self.pull_status,
            replay_dir=self.replay_dir,
        )

    def local_sessions(self, extra_dir=""):
        return discover_local_sessions([extra_dir, self.replay_dir, ssh.ROOT / "datasets", ssh.REPO_ROOT])

    async def replay_loop(self):
        while True:
            start = asyncio.get_running_loop().time()
            if self.clients and self.player is not None:
                d, u, m = await worker(self.player.frame)
                self.publish(d, u, m)
            hz = self.player.cfg["stream_hz"] if self.player is not None else 10.0
            await asyncio.sleep(
                max(0.005, 1.0 / max(2.0, hz) - (asyncio.get_running_loop().time() - start))
            )

    def publish(self, d, u, m):
        data = ws.pack_frame(d, u, dict(m, console=self.status()))
        for q in self.clients:
            if q.full():
                q.get_nowait()
            q.put_nowait(data)

    async def simulate(self):
        while True:
            start = asyncio.get_running_loop().time()
            if self.clients:
                self.publish(*self.demo.frame())
            await asyncio.sleep(
                max(0.001, 1 / self.demo.cfg["stream_hz"] - (asyncio.get_running_loop().time() - start))
            )

    async def monitor_tcp(self):
        while True:
            self.tcp = await worker(ssh.probe, self.host)
            await asyncio.sleep(5)

    async def live(self):
        while True:
            try:
                self.tcp = await worker(ssh.probe, self.host)
                if self.tcp is None:
                    raise OSError("X30 TCP 22 离线")
                self.message = "正在校验同步机载脚本"
                await worker(ssh.sync_remote_scripts, self.host, self.user)
                self.proc = ssh.launch(self.host, self.user)
                self.message = "正在等待机载首帧"
                monitor = asyncio.create_task(self.monitor_tcp())
                frames = ssh.frames(self.proc)
                while True:
                    d, u, m = await asyncio.wait_for(worker(next, frames), 40)
                    self.message = ""
                    ssh.send(self.proc, dict(cmd="ack", seq=m["seq"]))
                    self.publish(d, u, m)
            except (
                OSError,
                ValueError,
                RuntimeError,
                EOFError,
                subprocess.SubprocessError,
                asyncio.TimeoutError,
            ) as exc:
                self.message = str(exc) or "机载数据超时"
            finally:
                if self.proc:
                    monitor.cancel()
                    p, self.proc = self.proc, None
                    with contextlib.suppress(OSError):
                        p.stdin.close()
                        if p.poll() is None:
                            p.terminate()
                    await worker(p.wait)
                    p.stdout.close()
            await asyncio.sleep(4)

    async def stop(self):
        if self.source:
            self.source.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await self.source
            self.source = None
        for q in self.clients:
            while not q.empty():
                q.get_nowait()

    async def switch(self, mode, host, replay_dir=""):
        host = str(ipaddress.IPv4Address(host))
        if mode not in ("auto", "demo", "ssh", "replay"):
            raise ValueError()
        if mode == "replay":
            cand_dir = replay_dir or self.replay_dir
            chosen = None
            if cand_dir and is_session_dir(cand_dir):
                chosen = cand_dir
            else:
                found = await worker(self.local_sessions, cand_dir)
                if found:
                    chosen = found[0]["path"]
            if not chosen:
                raise FileNotFoundError("未找到本地数据集会话，请先拉取或指定有效会话目录")
            new_player = await worker(DatasetPlayer, chosen)
            await self.stop()
            self.host = host
            self.tcp = None
            self.demo = None
            self.player = new_player
            self.replay_dir = str(new_player.session_dir)
            self.mode = "replay"
            self.message = "正在回放本地会话: " + new_player.session_id
            self.source = asyncio.create_task(self.replay_loop())
            return
        await self.stop()
        self.player = None
        self.message = ""
        self.host = host
        self.tcp = None
        if mode == "auto":
            self.tcp = await worker(ssh.probe, host)
            mode = "ssh" if self.tcp is not None else "demo"
            if mode == "demo":
                self.message = "当前机器狗离线，已进入仿真预览，狗开机后点击‘连接实机’即可自动切入"
        self.mode = mode
        self.demo = Demo() if mode == "demo" else None
        self.source = asyncio.create_task(self.simulate() if self.demo else self.live())

    async def _run_pull(self, host, user, session_id, target_dir, unpack_bin):
        def _on_prog(label, nbytes):
            mb = nbytes / (1024 * 1024)
            self.pull_status = dict(
                state="running",
                session_id=session_id,
                output_dir="",
                message="正在拉取 %s (%.1f MB)…" % (label, mb),
                bytes=int(nbytes),
            )

        try:
            res = await worker(
                ssh.pull_dataset_session,
                host,
                user,
                session_id,
                target_dir,
                unpack_bin,
                "amov-uav",
                _on_prog,
            )
            tot_mb = (res["dog_bytes"] + res["uav_bytes"]) / (1024 * 1024)
            warn = (" · 注意: " + "; ".join(res["warnings"])) if res.get("warnings") else ""
            self.pull_status = dict(
                state="done",
                session_id=session_id,
                output_dir=res["output_dir"],
                message="拉取完成 (%.1f MB) -> %s%s" % (tot_mb, res["output_dir"], warn),
                bytes=int(res["dog_bytes"] + res["uav_bytes"]),
            )
        except Exception as exc:
            self.pull_status = dict(
                state="error",
                session_id=session_id,
                output_dir="",
                message="拉取失败: " + str(exc)[:240],
                bytes=0,
            )

    async def control(self, obj):
        cmd = obj.get("cmd")
        try:
            if cmd == "list_local_datasets":
                sessions = await worker(self.local_sessions, str(obj.get("dir") or ""))
                return dict(type="ok", cmd=cmd, sessions=sessions)
            if cmd == "replay_control":
                if self.mode != "replay" or self.player is None:
                    raise RuntimeError("当前未处于本地数据集回放模式")
                self.player.apply_replay_control(obj)
                if self.clients:
                    d, u, m = await worker(self.player.frame)
                    self.publish(d, u, m)
                return dict(type="ok", cmd=cmd)
            if cmd == "pick_local_dir":
                chosen = await worker(ssh.pick_local_folder, str(obj.get("initial_dir") or ""))
                return dict(type="ok", cmd=cmd, path=chosen)
            if cmd == "list_datasets":
                if self.mode == "demo" and self.demo is not None:
                    return dict(type="ok", cmd=cmd, sessions=list(self.demo.sim_sessions))
                host = str(ipaddress.IPv4Address(obj.get("host", self.host)))
                user = obj.get("user", self.user)
                ssh.ssh(host, user)
                sessions = await worker(ssh.list_remote_datasets, host, user)
                return dict(type="ok", cmd=cmd, sessions=sessions)
            if cmd == "pull_dataset":
                if self.pull_status.get("state") == "running":
                    raise RuntimeError("已有数据集正在拉取中，请稍候")
                sid = str(obj.get("session_id") or "").strip()
                if not ssh.SAFE_SESSION_RE.fullmatch(sid):
                    raise ValueError("请先选择有效的远端采集会话")
                if self.mode == "demo" and self.tcp is None:
                    raise RuntimeError("当前为离线仿真模式，连接实机后可拉取真实无损数据")
                host = str(ipaddress.IPv4Address(obj.get("host", self.host)))
                user = obj.get("user", self.user)
                ssh.ssh(host, user)
                target_dir = str(obj.get("target_dir") or "").strip()
                unpack_bin = bool(obj.get("unpack_bin", True))
                self.pull_status = dict(
                    state="running",
                    session_id=sid,
                    output_dir="",
                    message="正在建立双端 SSH 归档拉取通道…",
                    bytes=0,
                )
                self.pull_task = asyncio.create_task(self._run_pull(host, user, sid, target_dir, unpack_bin))
                return dict(type="ok", cmd=cmd, session_id=sid)

            if self.busy.locked():
                raise RuntimeError("正在切换或配对")
            async with self.busy:
                if cmd in ("switch_source_mode", "sync_remote_scripts", "sync_uav_scripts", "setup_ssh_key"):
                    host = str(ipaddress.IPv4Address(obj.get("host", self.host)))
                    user = obj.get("user", self.user)
                    ssh.ssh(host, user)
                    if cmd == "setup_ssh_key":
                        await worker(ssh.setup_ssh_key, host, user, obj["password"])
                        self.user = user
                    elif cmd == "sync_uav_scripts":
                        await worker(ssh.sync_uav_scripts, host, user)
                        if self.mode == "ssh":
                            await self.switch("ssh", host)
                    elif cmd == "sync_remote_scripts":
                        if self.mode == "ssh":
                            await self.switch("ssh", host)
                        else:
                            await worker(ssh.sync_remote_scripts, host, user)
                    else:
                        self.user = user
                        await self.switch(obj["mode"], host, str(obj.get("replay_dir") or ""))
                elif self.player:
                    self.player.control(obj)
                elif self.demo:
                    self.demo.control(obj)
                elif self.proc:
                    ssh.send(self.proc, validate_control(obj))
                else:
                    raise RuntimeError("等待 SSH 连接")
            return dict(type="ok", cmd=cmd)
        except (KeyError, OSError, ValueError, TypeError, RuntimeError, subprocess.SubprocessError) as exc:
            return dict(type="error", message=str(exc)[:400])


async def main(args):
    app = Console(args.x30_host, replay_dir=getattr(args, "replay_dir", ""))
    server = await asyncio.start_server(lambda r, w: ws.handle(r, w, app), args.host, args.port)
    print(f"http://{args.host}:{args.port}", flush=True)
    async with server:
        try:
            async with app.busy:
                await app.switch(args.mode, args.x30_host, getattr(args, "replay_dir", ""))
            await server.serve_forever()
        finally:
            await app.stop()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--mode", choices=["auto", "demo", "ssh", "replay"], default="auto")
    p.add_argument("--x30-host", default="192.168.1.106")
    p.add_argument("--replay-dir", default="")
    try:
        asyncio.run(main(p.parse_args()))
    except KeyboardInterrupt:
        pass
