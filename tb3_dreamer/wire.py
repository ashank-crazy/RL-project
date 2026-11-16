"""Wire protocol between the RL side and the robot server.

Length-prefixed JSON over TCP. Standard library only, Python 3.10 compatible:
this file is imported by the robot server on the ROS system interpreter.

Requests (client -> server):
    {"cmd": "ping"}
    {"cmd": "info"}
    {"cmd": "reset", "start": [x, y, yaw] | null, "goal": [x, y] | null}
    {"cmd": "step", "v": float, "w": float}
    {"cmd": "stop"}

Responses (server -> client):
    {"ok": true, ...payload}   or   {"ok": false, "error": "..."}

An observation payload is a dict with keys
    t, ranges, angle_min, angle_inc, pose [x, y, yaw], vel [v, w], collision, stale
and is turned into a RawObs by tb3_dreamer.env.core.RawObs.from_dict.
"""

import json
import socket
import struct

_HEADER = struct.Struct("!I")
MAX_MESSAGE_BYTES = 16 * 1024 * 1024


def send_msg(sock: socket.socket, obj) -> None:
    data = json.dumps(obj, separators=(",", ":")).encode("utf-8")
    if len(data) > MAX_MESSAGE_BYTES:
        raise ValueError(f"message too large: {len(data)} bytes")
    sock.sendall(_HEADER.pack(len(data)) + data)


def recv_exact(sock: socket.socket, n: int) -> bytes:
    chunks = []
    remaining = n
    while remaining > 0:
        chunk = sock.recv(min(remaining, 1 << 16))
        if not chunk:
            raise ConnectionError("socket closed")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def recv_msg(sock: socket.socket):
    """Return the next decoded message, or None if the peer closed cleanly."""
    try:
        header = recv_exact(sock, _HEADER.size)
    except ConnectionError:
        return None
    (length,) = _HEADER.unpack(header)
    if length > MAX_MESSAGE_BYTES:
        raise ValueError(f"message too large: {length} bytes")
    return json.loads(recv_exact(sock, length).decode("utf-8"))
