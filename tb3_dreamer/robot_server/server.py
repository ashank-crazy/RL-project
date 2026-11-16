"""TCP server that exposes the robot to one RL client at a time."""

import socket
import threading
import time
import traceback

from tb3_dreamer.wire import recv_msg, send_msg


class RobotServer:
    def __init__(self, cfg, node, resetter):
        self.cfg = cfg
        self.node = node
        self.resetter = resetter
        self.host = cfg.get("host", "0.0.0.0")
        self.port = int(cfg.get("port", 5555))
        self.dt = float(cfg.get("control_dt", 0.1))
        self.stale_after = float(cfg.get("stale_s", 0.5))
        lim = cfg.get("limits", {})
        self.v_max = float(lim.get("v_max", 0.26))
        self.w_max = float(lim.get("w_max", 1.82))
        self.stop_dist = float(lim.get("stop_dist", 0.13))
        self.front_cone = float(lim.get("front_cone_deg", 60))
        self.steps = 0
        self.safety_stops = 0
        self._running = True

    # ----- lifecycle ----------------------------------------------------
    def serve_forever(self):
        log = self.node.get_logger()
        wait = float(self.cfg.get("wait_for_data_s", 30.0))
        log.info("waiting up to %.0fs for scan + pose..." % wait)
        if not self.node.wait_for_data(wait):
            log.warn("no scan/pose received yet; serving anyway (observations will be marked stale)")
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.port))
        srv.listen(1)
        log.info("robot server listening on %s:%d (mode=%s)" % (self.host, self.port, self.cfg.get("mode")))
        try:
            while self._running:
                conn, addr = srv.accept()
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                log.info("client connected from %s:%d" % addr)
                try:
                    self._handle(conn)
                except Exception:
                    log.error("client handler crashed:\n" + traceback.format_exc())
                finally:
                    self.node.stop()
                    conn.close()
                    log.info("client disconnected; robot stopped")
        finally:
            self.node.stop()
            srv.close()

    def _handle(self, conn):
        while True:
            msg = recv_msg(conn)
            if msg is None:
                return
            try:
                resp = self._dispatch(msg)
            except Exception as e:
                self.node.get_logger().error("error handling %r: %s" % (msg.get("cmd"), traceback.format_exc()))
                self.node.stop()
                resp = {"ok": False, "error": "%s: %s" % (type(e).__name__, e)}
            send_msg(conn, resp)

    # ----- commands -----------------------------------------------------
    def _dispatch(self, msg):
        cmd = msg.get("cmd")
        if cmd == "ping":
            return {"ok": True, "t": time.time()}
        if cmd == "info":
            return {"ok": True, "info": {
                "mode": self.cfg.get("mode"), "control_dt": self.dt,
                "v_max": self.v_max, "w_max": self.w_max, "steps": self.steps}}
        if cmd == "reset":
            obs = self.resetter.reset(msg.get("start"), msg.get("goal"))
            return {"ok": True, "obs": obs}
        if cmd == "step":
            v, w = self._clamp(float(msg.get("v", 0.0)), float(msg.get("w", 0.0)))
            self.node.command(v, w)
            self.node.sleep(self.dt)
            self.steps += 1
            return {"ok": True, "obs": self.node.observe(self.stale_after)}
        if cmd == "stop":
            self.node.stop()
            return {"ok": True}
        return {"ok": False, "error": "unknown command %r" % cmd}

    def _clamp(self, v, w):
        v = max(-self.v_max, min(self.v_max, v))
        w = max(-self.w_max, min(self.w_max, w))
        if v > 0.0 and self.node.front_min(self.front_cone) < self.stop_dist:
            self.safety_stops += 1
            v = 0.0
        return v, w
