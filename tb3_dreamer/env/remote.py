"""RobotBridge that talks to the robot server (tb3_dreamer.robot_server) over TCP."""

from __future__ import annotations

import os
import socket
import time

from tb3_dreamer.env.bridge import RobotBridge
from tb3_dreamer.env.core import RawObs
from tb3_dreamer.wire import recv_msg, send_msg


class RemoteBridge(RobotBridge):
    accepts_via = True
    def __init__(self, cfg: dict):
        r = cfg.get("remote", {})
        # Where the server is depends on the machine, not the experiment: TB3_REMOTE_HOST / TB3_REMOTE_PORT
        # override the config, e.g. TB3_REMOTE_HOST=127.0.0.1 on the GPU box when reaching the robot by SSH tunnel.
        self.host = os.environ.get("TB3_REMOTE_HOST") or str(r.get("host", "127.0.0.1"))
        self.port = int(os.environ.get("TB3_REMOTE_PORT") or r.get("port", 5555))
        self.timeout = float(r.get("timeout_s", 30.0))
        self.connect_retries = int(r.get("connect_retries", 60))
        self.connect_wait = float(r.get("connect_wait_s", 2.0))
        self.sock: socket.socket | None = None
        self.info: dict = {}
        self.connect()

    # ----- connection ---------------------------------------------------
    def connect(self) -> None:
        self._close_socket()
        last_err = None
        for attempt in range(self.connect_retries):
            try:
                sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.sock = sock
                self.info = self._call({"cmd": "info"}).get("info", {})
                print(f"[RemoteBridge] connected to {self.host}:{self.port} mode={self.info.get('mode')}")
                return
            except OSError as e:
                last_err = e
                self._close_socket()
                if attempt == 0:
                    print(f"[RemoteBridge] waiting for robot server at {self.host}:{self.port} ({e})")
                time.sleep(self.connect_wait)
        raise ConnectionError(f"could not reach robot server at {self.host}:{self.port}: {last_err}")

    def _close_socket(self) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None

    def _call(self, msg: dict) -> dict:
        if self.sock is None:
            raise ConnectionError("not connected")
        send_msg(self.sock, msg)
        resp = recv_msg(self.sock)
        if resp is None:
            raise ConnectionError("robot server closed the connection")
        if not resp.get("ok", False):
            raise RuntimeError(f"robot server error for {msg.get('cmd')}: {resp.get('error')}")
        return resp

    def _call_retry(self, msg: dict) -> dict:
        try:
            return self._call(msg)
        except (ConnectionError, OSError) as e:
            print(f"[RemoteBridge] connection lost ({e}); reconnecting")
            self.connect()
            return self._call(msg)

    # ----- RobotBridge --------------------------------------------------
    def reset(self, start_pose, goal_xy, via=None) -> RawObs:
        msg = {
            "cmd": "reset",
            "start": None if start_pose is None else [float(x) for x in start_pose],
            "goal": None if goal_xy is None else [float(x) for x in goal_xy],
        }
        if via:   # waypoints for the drive back (robot server >= 2026-12-01; older ones ignore the key)
            msg["via"] = [[float(w[0]), float(w[1])] for w in via]
        return RawObs.from_dict(self._call_retry(msg)["obs"])

    def step(self, v: float, w: float) -> RawObs:
        return RawObs.from_dict(self._call_retry({"cmd": "step", "v": float(v), "w": float(w)})["obs"])

    def stop(self) -> None:
        try:
            self._call({"cmd": "stop"})
        except (ConnectionError, OSError, RuntimeError) as e:
            print(f"[RemoteBridge] stop failed: {e}")

    def close(self) -> None:
        self.stop()
        self._close_socket()
