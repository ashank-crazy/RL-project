"""RemoteBridge against a fake robot server that wraps the mock. No ROS needed."""

import socket
import threading

import numpy as np

from tb3_dreamer.config import load_config
from tb3_dreamer.env.gym_env import TurtleBot3NavEnv
from tb3_dreamer.env.mock import MockBridge
from tb3_dreamer.wire import recv_msg, send_msg


class FakeServer(threading.Thread):
    def __init__(self, cfg):
        super().__init__(daemon=True)
        self.bridge = MockBridge(cfg, seed=0)
        self.sock = socket.socket()
        self.sock.bind(("127.0.0.1", 0))
        self.sock.listen(1)
        self.port = self.sock.getsockname()[1]
        self.requests = []

    def run(self):
        conn, _ = self.sock.accept()
        while True:
            msg = recv_msg(conn)
            if msg is None:
                break
            self.requests.append(msg["cmd"])
            if msg["cmd"] == "info":
                send_msg(conn, {"ok": True, "info": {"mode": "fake"}})
            elif msg["cmd"] == "reset":
                send_msg(conn, {"ok": True, "obs": self.bridge.reset(msg["start"], msg["goal"]).to_dict()})
            elif msg["cmd"] == "step":
                send_msg(conn, {"ok": True, "obs": self.bridge.step(msg["v"], msg["w"]).to_dict()})
            elif msg["cmd"] == "stop":
                self.bridge.stop()
                send_msg(conn, {"ok": True})
            else:
                send_msg(conn, {"ok": False, "error": "unknown"})
        conn.close()


def test_remote_bridge_matches_mock():
    cfg = load_config("configs/env/mock.yaml", {"mock.lidar_noise": 0.0})
    server = FakeServer(cfg)
    server.start()
    remote_cfg = load_config("configs/env/gazebo.yaml", {"remote.port": server.port, "remote.host": "127.0.0.1",
                                                         "obs.lidar_dropout": 0.0})
    env = TurtleBot3NavEnv(remote_cfg, seed=0)
    # within the small-area task's bounds (+-0.7 m) and reachable at v_max 0.10 m/s in 60 steps
    obs, info = env.reset(options={"start": [0.0, 0.0, 0.0], "goal": [0.5, 0.0]})
    assert np.isclose(info["dist"], 0.5)
    total = 0.0
    for _ in range(60):
        obs, r, term, trunc, info = env.step(np.array([1.0, 0.0], np.float32))
        total += r
        if term:
            break
    assert info["success"], info
    env.close()
    assert server.requests[0] == "info"
    assert "stop" in server.requests


def test_remote_host_env_override(monkeypatch):
    cfg = load_config("configs/env/mock.yaml", {"mock.lidar_noise": 0.0})
    server = FakeServer(cfg)
    server.start()
    monkeypatch.setenv("TB3_REMOTE_HOST", "127.0.0.1")
    monkeypatch.setenv("TB3_REMOTE_PORT", str(server.port))
    # the config points somewhere unreachable; the environment variables win
    remote_cfg = load_config("configs/env/real.yaml", {"remote.host": "203.0.113.1", "remote.connect_retries": 1})
    env = TurtleBot3NavEnv(remote_cfg, seed=0)
    env.close()
    assert server.requests[0] == "info"
