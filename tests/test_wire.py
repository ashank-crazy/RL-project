import socket
import threading

import numpy as np

from tb3_dreamer.env.core import RawObs
from tb3_dreamer.wire import recv_msg, send_msg


def test_roundtrip_over_socketpair():
    a, b = socket.socketpair()
    obs = RawObs(t=1.5, ranges=np.linspace(0.1, 3.5, 360), angle_min=0.0, angle_inc=2 * np.pi / 360,
                 pose=np.array([0.1, -0.2, 0.3]), vel=np.array([0.1, 0.0]), collision=False, stale=True)
    msg = {"ok": True, "obs": obs.to_dict()}

    def sender():
        send_msg(a, msg)
        a.close()

    t = threading.Thread(target=sender)
    t.start()
    got = recv_msg(b)
    t.join()
    assert got["ok"] is True
    back = RawObs.from_dict(got["obs"])
    assert back.stale is True
    assert np.allclose(back.ranges, obs.ranges, atol=1e-6)
    assert np.allclose(back.pose, obs.pose)
    assert recv_msg(b) is None  # peer closed
    b.close()


def test_large_scan_fits():
    a, b = socket.socketpair()
    ranges = [3.5] * 3600
    threading.Thread(target=lambda: send_msg(a, {"ranges": ranges})).start()
    assert len(recv_msg(b)["ranges"]) == 3600
    a.close()
    b.close()
