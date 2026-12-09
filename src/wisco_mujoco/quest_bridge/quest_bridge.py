#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 the project authors
"""Quest -> ROS 2 bridge for the arm's Quest teleop scaffold.

Serves a small WebXR page, receives the right controller's pose and grip over a
WebSocket, and publishes the two topics the scaffold subscribes to:
    quest/right/pose   geometry_msgs/PoseStamped   (frame_id "xr_stage")
    quest/right/grip   std_msgs/Bool
It never talks to the arm. Standard library only, plus rclpy when publishing.

Safety: the published grip is forced False, and stays False until the physical
grip is released and pressed again, after any of: a lost or replaced connection,
no data for --stale seconds, lost controller tracking, malformed data, or a hand
speed above --max-speed. The server binds to localhost only and rejects
WebSocket connections from non-localhost web pages.

Run (on the Pi, after `arm-env`; --dry-run needs no ROS):
    taskset -c 0-3 python3 quest_bridge.py --dry-run
    taskset -c 0-3 python3 quest_bridge.py
Then open http://localhost:8443/ in the Quest browser.
"""
import argparse
import asyncio
import base64
import hashlib
import json
import math
import struct
import time
import traceback
from urllib.parse import urlparse

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
MAX_FRAME = 65536


def log(msg):
    print("[%s] %s" % (time.strftime("%H:%M:%S"), msg), flush=True)

PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Quest bridge</title>
<style>
body{font:18px/1.5 system-ui,sans-serif;margin:24px;max-width:34em}
button{font:inherit;padding:12px 24px}
#s{margin-top:16px}
</style></head><body>
<h2>Quest bridge</h2>
<button id="go" disabled>Start</button>
<p id="s">Connecting to the bridge...</p>
<canvas id="c" width="2" height="2" style="display:none"></canvas>
<script>
const $ = id => document.getElementById(id), say = t => { $('s').textContent = t; };
let ws, seq = 0, sess = null, ref = null, gl = null, src = null, lastState = '';

let retry = 1000, stopRetry = false;
function connect() {
  ws = new WebSocket('ws://' + location.host + '/ws');
  ws.onopen = () => { retry = 1000; $('go').disabled = false;
    say('Connected. Press Start, then hold the right grip to move the arm target. Press B on the right controller to stop.'); };
  ws.onclose = () => {
    $('go').disabled = true;
    if (sess) sess.end().catch(() => {});
    if (stopRetry) return;
    say('Disconnected from the bridge. Retrying...');
    setTimeout(connect, retry); retry = Math.min(retry * 1.5, 5000);
  };
  ws.onmessage = e => { try { const s = JSON.parse(e.data).state;
    if (s === 'replaced') { stopRetry = true; if (sess) sess.end().catch(() => {});
      say('Another page took over the bridge. Reload this page to use it here.'); return; }
    buzz(s); } catch (_) {} };
}

function buzz(s) {
  if (s === lastState) return;
  lastState = s;
  const a = src && src.gamepad && src.gamepad.hapticActuators && src.gamepad.hapticActuators[0];
  if (!a || !a.pulse) return;
  try { if (s === 'engaged') a.pulse(0.6, 60); else if (s === 'blocked') a.pulse(1, 200); } catch (_) {}
}

function send(o) {
  if (ws && ws.readyState === 1 && ws.bufferedAmount < 16384) {
    o.seq = seq++; o.t = performance.now() / 1000; ws.send(JSON.stringify(o));
  }
}

$('go').onclick = async () => {
  if (!navigator.xr) { say('This browser has no WebXR. Open the page in the Quest browser.'); return; }
  const mode = (await navigator.xr.isSessionSupported('immersive-ar')) ? 'immersive-ar' : 'immersive-vr';
  try {
    sess = await navigator.xr.requestSession(mode, { optionalFeatures: ['local-floor'] });
    gl = $('c').getContext('webgl', { xrCompatible: true, alpha: true });
    await sess.updateRenderState({ baseLayer: new XRWebGLLayer(sess, gl) });
    ref = await sess.requestReferenceSpace('local-floor').catch(() => sess.requestReferenceSpace('local'));
    sess.addEventListener('end', () => { send({ valid: false }); sess = null;
      say(ws && ws.readyState === 1 ? 'Session ended. Press Start to resume.' :
        stopRetry ? 'Another page took over the bridge. Reload this page to use it here.' :
        'Disconnected from the bridge. Retrying...'); });
    sess.requestAnimationFrame(frame);
    say('Running (' + mode + ').');
  } catch (e) { say('Could not start the session: ' + e.message); }
};

function frame(time, xrf) {
  if (!sess) return;
  src = null;
  for (const s of sess.inputSources) if (s.handedness === 'right' && s.gamepad && s.gripSpace) src = s;
  const stop = src && src.gamepad.buttons[5];
  if (stop && stop.pressed) { sess.end().catch(() => {}); return; }   // B button ends the session
  sess.requestAnimationFrame(frame);
  gl.bindFramebuffer(gl.FRAMEBUFFER, sess.renderState.baseLayer.framebuffer);
  gl.clearColor(0, 0, 0, 0); gl.clear(gl.COLOR_BUFFER_BIT);
  const pose = src && xrf.getPose(src.gripSpace, ref);
  if (!pose || pose.emulatedPosition) { send({ valid: false }); return; }
  const p = pose.transform.position, q = pose.transform.orientation, b = src.gamepad.buttons;
  send({ valid: true, p: [p.x, p.y, p.z], q: [q.x, q.y, q.z, q.w],
         grip: !!(b[1] && b[1].pressed), gv: b[1] ? b[1].value : 0, trig: b[0] ? b[0].value : 0 });
}
connect();
</script></body></html>
"""


class Bridge:
    """Frame filter and safety gate. Pure logic: publishes through `pub`."""

    def __init__(self, pub, max_speed=5.0, stale_s=0.25):
        self.pub, self.max_speed, self.stale_s = pub, max_speed, stale_s
        self.blocked = False          # grip ignored until physically released
        self.last_seq, self.last_t, self.last_p = -1, None, None
        self.last_rx = time.monotonic()
        self.state, self.on_state = "released", None
        self.err_t = 0.0

    def reset_link(self):
        """New, replaced or dropped connection: require a fresh grip press."""
        self.blocked = True
        self.last_seq, self.last_t, self.last_p = -1, None, None

    def _emit(self, pose, grip, state):
        try:
            self.pub.publish(pose, grip)
        except Exception:
            if time.monotonic() - self.err_t > 2.0:
                self.err_t = time.monotonic()
                log("ERROR publishing to ROS, so the arm side is NOT receiving data:")
                traceback.print_exc()
        if state != self.state:
            self.state = state
            if self.on_state:
                self.on_state(state)

    def frame(self, m, now):
        try:
            seq, t, valid = int(m["seq"]), float(m["t"]), bool(m["valid"])
            grip = bool(m.get("grip", False))
            if valid:
                p = [float(v) for v in m["p"]]
                q = [float(v) for v in m["q"]]
                if len(p) != 3 or len(q) != 4 or not all(map(math.isfinite, p + q)):
                    raise ValueError("bad pose")
                n = math.sqrt(sum(v * v for v in q))
                if n < 1e-6:
                    raise ValueError("zero quaternion")
                q = [v / n for v in q]
        except (KeyError, TypeError, ValueError):
            self.blocked = True
            self._emit(None, False, "blocked")
            return
        if seq <= self.last_seq:      # out of order or duplicate
            return
        self.last_seq, self.last_rx = seq, now
        if not valid:                 # tracking lost
            self.blocked = True
            self.last_p = self.last_t = None
            self._emit(None, False, "blocked" if grip else "released")
            return
        if self.last_p is not None and t > self.last_t:
            d = math.dist(p, self.last_p)
            if d > 0.05 and d / (t - self.last_t) > self.max_speed:
                self.blocked = True   # implausible jump
        self.last_p, self.last_t = p, t
        if not grip:
            self.blocked = False
        engaged = grip and not self.blocked
        state = "engaged" if engaged else ("blocked" if grip else "released")
        self._emit((p, q), engaged, state)

    def tick(self, now):
        """Watchdog: no data for stale_s means grip released."""
        if now - self.last_rx > self.stale_s:
            self.blocked = True
            self._emit(None, False, "released")


class PrintPublisher:
    def __init__(self):
        self.t = 0.0

    def publish(self, pose, grip):
        now = time.monotonic()
        if now - self.t >= 0.2:
            self.t = now
            p = "none" if pose is None else "(%+.3f %+.3f %+.3f)" % tuple(pose[0])
            print("pose %s  grip %s" % (p, grip), flush=True)

    def close(self):
        pass


class RosPublisher:
    def __init__(self):
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from std_msgs.msg import Bool
        self.rclpy, self.PoseStamped, self.Bool = rclpy, PoseStamped, Bool
        rclpy.init()
        self.node = rclpy.create_node("quest_bridge")
        self.pose_pub = self.node.create_publisher(PoseStamped, "quest/right/pose", 10)
        self.grip_pub = self.node.create_publisher(Bool, "quest/right/grip", 10)

    def publish(self, pose, grip):
        if pose is not None:
            m = self.PoseStamped()
            m.header.stamp = self.node.get_clock().now().to_msg()
            m.header.frame_id = "xr_stage"
            m.pose.position.x, m.pose.position.y, m.pose.position.z = pose[0]
            o = m.pose.orientation
            o.x, o.y, o.z, o.w = pose[1]
            self.pose_pub.publish(m)
        self.grip_pub.publish(self.Bool(data=bool(grip)))

    def close(self):
        self.node.destroy_node()
        self.rclpy.shutdown()


def ws_frame(opcode, payload=b""):
    n = len(payload)
    if n < 126:
        head = bytes([0x80 | opcode, n])
    elif n < 65536:
        head = bytes([0x80 | opcode, 126]) + struct.pack(">H", n)
    else:
        head = bytes([0x80 | opcode, 127]) + struct.pack(">Q", n)
    return head + payload


async def read_frame(reader):
    b1, b2 = await reader.readexactly(2)
    ln = b2 & 0x7F
    if ln == 126:
        ln = struct.unpack(">H", await reader.readexactly(2))[0]
    elif ln == 127:
        ln = struct.unpack(">Q", await reader.readexactly(8))[0]
    if ln > MAX_FRAME or not (b2 & 0x80) or not (b1 & 0x80):
        raise ValueError("unsupported frame")   # oversize, unmasked or fragmented
    mask = await reader.readexactly(4)
    data = await reader.readexactly(ln)
    return b1 & 0x0F, bytes(b ^ mask[i & 3] for i, b in enumerate(data))


def http(status, body, ctype="text/html; charset=utf-8"):
    b = body.encode() if isinstance(body, str) else body
    return ("HTTP/1.1 %s\r\nContent-Type: %s\r\nContent-Length: %d\r\n"
            "Cache-Control: no-store\r\nConnection: close\r\n\r\n" % (status, ctype, len(b))).encode() + b


def origin_ok(origin):
    return not origin or (urlparse(origin).hostname or "") in ("localhost", "127.0.0.1", "::1")


class Server:
    def __init__(self, bridge):
        self.bridge, self.client = bridge, None
        bridge.on_state = self.push

    def push(self, state):
        if self.client:
            try:
                self.client.write(ws_frame(1, json.dumps({"state": state}).encode()))
            except Exception:
                pass

    async def handle(self, reader, writer):
        try:
            head = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), 5)
            lines = head.decode("latin-1").split("\r\n")
            method, path = lines[0].split(" ")[:2]
            h = {k.strip().lower(): v.strip() for k, v in (l.split(":", 1) for l in lines[1:] if ":" in l)}
            if h.get("upgrade", "").lower() == "websocket" and path.startswith("/ws"):
                if not origin_ok(h.get("origin")):
                    log("rejected a WebSocket from origin %s" % h.get("origin"))
                    writer.write(http("403 Forbidden", "Origin not allowed"))
                    return
                acc = base64.b64encode(hashlib.sha1((h["sec-websocket-key"] + WS_GUID).encode()).digest()).decode()
                writer.write(("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
                              "Connection: Upgrade\r\nSec-WebSocket-Accept: %s\r\n\r\n" % acc).encode())
                log("WebSocket connected (%s)" % h.get("user-agent", "?")[:70])
                await self.ws_loop(reader, writer)
            elif method == "GET" and path in ("/", "/index.html"):
                log("page loaded")
                writer.write(http("200 OK", PAGE))
            elif method == "GET" and path == "/health":
                writer.write(http("200 OK", json.dumps({"state": self.bridge.state}), "application/json"))
            else:
                writer.write(http("404 Not Found", "Not found"))
        except (asyncio.IncompleteReadError, ConnectionError, asyncio.TimeoutError) as e:
            if self.client is writer:
                log("WebSocket dropped (%s)" % type(e).__name__)
        except Exception:
            log("ERROR handling a connection:")
            traceback.print_exc()
        finally:
            if self.client is writer:
                self.client = None
                self.bridge.reset_link()
            try:
                writer.close()
            except Exception:
                pass

    async def ws_loop(self, reader, writer):
        if self.client:                       # newest connection wins
            log("a second page connected: replacing the first")
            try:
                self.client.write(ws_frame(1, json.dumps({"state": "replaced"}).encode()))
            except Exception:
                pass
            self.client.close()
        self.client = writer
        self.bridge.reset_link()
        while True:
            op, data = await read_frame(reader)
            if op == 1:
                try:
                    msg = json.loads(data)
                except ValueError:
                    msg = {}
                self.bridge.frame(msg if isinstance(msg, dict) else {}, time.monotonic())
            elif op == 9:
                writer.write(ws_frame(10, data))
            elif op == 8:
                log("WebSocket closed by the page")
                writer.write(ws_frame(8, data[:2]))
                return


async def watchdog(bridge):
    while True:
        await asyncio.sleep(0.05)
        bridge.tick(time.monotonic())


async def serve(pub, a):
    bridge = Bridge(pub, a.max_speed, a.stale)
    server = await asyncio.start_server(Server(bridge).handle, a.host, a.port)
    asyncio.create_task(watchdog(bridge))
    print("quest_bridge: http://localhost:%d/  (%s)" % (a.port, "dry run, no ROS" if a.dry_run else "publishing to ROS 2"),
          flush=True)
    async with server:
        await server.serve_forever()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8443)
    ap.add_argument("--max-speed", type=float, default=5.0, help="hand speed (m/s) above which the grip is dropped")
    ap.add_argument("--stale", type=float, default=0.25, help="seconds without data before the grip is dropped")
    ap.add_argument("--dry-run", action="store_true", help="print instead of publishing to ROS 2")
    a = ap.parse_args()
    pub = PrintPublisher() if a.dry_run else RosPublisher()
    try:
        asyncio.run(serve(pub, a))
    except KeyboardInterrupt:
        pass
    finally:
        pub.publish(None, False)
        pub.close()


if __name__ == "__main__":
    main()
