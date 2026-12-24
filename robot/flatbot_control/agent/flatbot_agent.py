#!/usr/bin/env python3
"""
flatbot_agent.py -- native fleet agent for **flatbot** (Jetson Orin Nano custom JetBot).

Unlike the classic jetbot_agent.py (Adafruit Motor HAT + INA219 running INSIDE the
jetbot_jupyter container), flatbot runs this agent NATIVELY on the Orin host. Its
motors/encoders and pack telemetry come from an RP2040 Pico co-processor over UART
(see [[pico-motor-controller-dev]]). The Pico link isn't wired to the Orin yet, so
drive commands are accepted + tracked and forwarded to the Pico when the link is
present, otherwise they safely no-op (motor.ok=false in /status).

Serves the exact HTTP contract the fleet server polls over its ssh -L tunnel:
    GET  /status   -> {ok, left, right, moving, uptime_s, battery, wifi, motor, agent, config}
    GET  /health   -> {ok:true}
    POST /drive    -> {left,right} in [-1,1]  (query or JSON body)
    POST /stop     -> zero motors
    GET  /config   -> current motor config
    POST /config   -> update motor config (server pushes per-bot tuning on connect)

Safety: a deadman watchdog stops the motors if no /drive arrives within DEADMAN_S.
Listens on 127.0.0.1:8100 (the server forwards 127.0.0.1:<local_port> -> here).
"""
import fcntl
import glob
import hashlib
import json
import os
import select
import struct
import subprocess
import termios
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn
from urllib.parse import urlparse, parse_qs

AGENT_VERSION = "flatbot-1.2.2"
PORT = int(os.environ.get("AGENT_PORT", "8100"))
BIND = os.environ.get("AGENT_BIND", "127.0.0.1")
# DIRECT DRIVE SOCKET: a low-latency raw-TCP channel on an allowlisted port (9090 is reachable from the
# fleet server; 8100 is firewall-blocked, which is why the HTTP API tunnels over SSH). This lets drive
# commands bypass the SSH tunnel entirely, so they don't queue behind the OAK MJPEG streams that share it.
# Token-gated (the SSH crypto isn't in this path). JSON-lines protocol; every command feeds the same deadman.
DRIVE_PORT = int(os.environ.get("DRIVE_PORT", "9090"))
DRIVE_TOKEN = os.environ.get("DRIVE_TOKEN", "flatbot-drive")
DEADMAN_S = 1.0
START = time.monotonic()   # MONOTONIC: the Jetson has no RTC -> boots with a stale clock, then NTP jumps it
                           # forward; a wall-clock (time.time()) uptime balloons by that jump. monotonic is immune.

# agent SHA (for the fleet's version auto-sync: server compares & redeploys on drift)
try:
    AGENT_SHA = hashlib.sha256(open(__file__, "rb").read()).hexdigest()[:12]
except Exception:
    AGENT_SHA = "unknown"

# ------------------------- motor config (pushed by server) -------------------------
# Same shape the classic agent accepts so the existing config-push path just works.
CONFIG = {
    "speed_scale": 1.0,   # global multiplier
    "trim": 0.0,          # steering bias (+ = veer right correction)
    "invert_left": False,
    "invert_right": False,
    "deadband": 0.0,      # min |cmd| that actually moves the wheels
    # --- LiDAR obstacle shield (LD19P) ---
    "shield": True,          # scale down/stop forward motion near an obstacle
    "shield_fwd_deg": 0,     # LiDAR bearing that is the robot's FORWARD (calibrate: drive fwd, see which bearing shrinks)
    "shield_half_deg": 45,   # half-width of the guarded cone (deg)
    "shield_stop_mm": 250,   # <= this in the travel cone -> block that translation
    "shield_slow_mm": 650,   # between stop & this -> linearly scale speed down
    # LiDAR self-occlusion mask: bearings where the scanner sees flatbot's OWN structure as a fixed close
    # return, dropped to 0 (no-return) at the source. [[lo,hi],...] deg, inclusive, wrap-aware.
    # CLEARED 2026-09-09: LiDAR RELOCATED so nothing blocks it anymore (raw scan has NO <250mm band) -> full
    # 360deg incl. forward is now real. Re-measure + re-add a mask ONLY if a new self-return band appears.
    "lidar_blind": [],
}
_cfg_lock = threading.Lock()


def _in_blind(b):
    """True if LiDAR bearing b (deg) falls in a configured self-occlusion arc (wrap-aware)."""
    for arc in CONFIG.get("lidar_blind") or []:
        try:
            lo, hi = int(arc[0]) % 360, int(arc[1]) % 360
        except Exception:
            continue
        if lo <= hi:
            if lo <= b <= hi:
                return True
        elif b >= lo or b <= hi:      # arc wraps past 0
            return True
    return False

MAX_MPS = 2.5             # agent-side safety clamp on velocity setpoints (m/s)


# ------------------------- Pico USB link (motor co-processor) -------------------------
def _find_pico():
    """Stable device path for the Pico. The by-id symlink survives the ttyACMx
    renumbering that happens on every Pico reset/replug, so prefer it."""
    for p in sorted(glob.glob("/dev/serial/by-id/*MicroPython*")):
        return p
    env = os.environ.get("PICO_DEV")
    if env and os.path.exists(env):
        return env
    for p in sorted(glob.glob("/dev/ttyACM*")):
        return p
    return None


class PicoLink:
    """Bidirectional ASCII link to the RP2040 drivetrain co-processor over USB CDC.

    Protocol (see pico-motor-controller-dev): send 'M l r' open-loop duty / 'V l r'
    velocity / 'S' stop; the Pico streams 'O <t> <odoL> <odoR> <vL> <vR>' odometry
    and (once power.py is merged) 'B <t> <mV> <mA> <mW> <soc> <flags>' pack telem.
    Absent device -> ok=False and writes no-op, so flatbot stays online + UI-drivable
    before the Pico is wired.
    """
    def __init__(self):
        self.ok = False
        self._fd = None
        self.dev = None
        self.battery = None      # {"percent","voltage","current_a","watts","uv","oc"} or None
        self.odom = None         # {"l","r","vl","vr"} counts + m/s, or None
        self.imu = None          # {"heading_deg","rate_dps"} or None (MPU-6050)
        self._buf = b""
        self._lock = threading.Lock()
        self._open()
        if self.ok:
            threading.Thread(target=self._reader, daemon=True).start()

    def _open(self):
        dev = _find_pico()
        if not dev:
            return
        try:
            fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            a = termios.tcgetattr(fd)
            a[0] = a[1] = a[3] = 0                                  # iflag oflag lflag: raw
            a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL     # 8N1, receiver on
            a[4] = a[5] = termios.B115200                           # ispeed/ospeed
            termios.tcsetattr(fd, termios.TCSANOW, a)
            self._fd, self.dev, self.ok = fd, dev, True
        except Exception:
            self._fd = None
            self.ok = False

    def _write(self, line):
        if not self.ok or self._fd is None:
            return False
        try:
            os.write(self._fd, (line + "\n").encode())
            return True
        except Exception:
            self.ok = False
            return False

    def drive(self, left, right):
        return self._write("M %.3f %.3f" % (left, right))

    def drive_vel(self, vl, vr):
        # closed-loop wheel speeds in m/s -> Pico velocity PID
        return self._write("V %.3f %.3f" % (vl, vr))

    def drive_twist(self, v, w):
        # linear m/s + angular rad/s -> Pico twist mode (heading-hold when w~=0)
        return self._write("T %.3f %.3f" % (v, w))

    def stop(self):
        return self._write("S")

    def relay(self, on):
        # power-cutoff relay on the Pico's GP22: K 1 = ON (energize/cut), K 0 = OFF (de-energize/powered)
        return self._write("K %d" % (1 if on else 0))

    def _reader(self):
        while self.ok:
            try:
                r, _, _ = select.select([self._fd], [], [], 0.5)
                if not r:
                    continue
                chunk = os.read(self._fd, 512)
            except OSError:
                time.sleep(0.2)
                continue
            if not chunk:
                continue
            self._buf += chunk
            while b"\n" in self._buf:
                idx = self._buf.index(b"\n")
                self._parse(self._buf[:idx].strip())
                self._buf = self._buf[idx + 1:]

    def _parse(self, raw):
        if not raw:
            return
        try:
            p = raw.decode(errors="ignore").split()
        except Exception:
            return
        if not p:
            return
        if p[0] == "O" and len(p) >= 6:
            try:
                with self._lock:
                    self.odom = {"l": int(p[2]), "r": int(p[3]),
                                 "vl": float(p[4]), "vr": float(p[5])}
            except Exception:
                pass
        elif p[0] == "B" and len(p) >= 7:
            try:
                mv, ma, mw, soc, fl = (int(p[2]), int(p[3]), int(p[4]), int(p[5]), int(p[6]))
                with self._lock:
                    self.battery = {"voltage": round(mv / 1000.0, 2),
                                    "current_a": round(ma / 1000.0, 3),
                                    "watts": round(mw / 1000.0, 2),
                                    "percent": soc,
                                    "uv": bool(fl & 1), "oc": bool(fl & 2)}
            except Exception:
                pass
        elif p[0] == "I" and len(p) >= 4:
            try:
                with self._lock:
                    self.imu = {"heading_deg": float(p[2]), "rate_dps": float(p[3])}
            except Exception:
                pass

    def zero_heading(self):
        return self._write("Z")


PICO = PicoLink()


# ------------------------- motor state -------------------------
class Motors:
    def __init__(self):
        self.left = 0.0
        self.right = 0.0
        self.vl = 0.0          # velocity setpoints (m/s), mode == 'vel'
        self.vr = 0.0
        self.tv = 0.0          # twist linear (m/s) / angular (rad/s), mode == 'twist'
        self.tw = 0.0
        self.mode = "duty"     # 'duty' (M) | 'vel' (V) | 'twist' (T, heading-hold)
        self.last_cmd = 0.0
        self._lock = threading.Lock()

    def _shape(self, left, right):
        with _cfg_lock:
            c = dict(CONFIG)
        s = c["speed_scale"]
        left, right = left * s, right * s
        # trim biases the pair; deadband suppresses tiny commands
        left += c["trim"]; right -= c["trim"]
        if c["invert_left"]:
            left = -left
        if c["invert_right"]:
            right = -right
        db = c["deadband"]
        if abs(left) < db:
            left = 0.0
        if abs(right) < db:
            right = 0.0
        return max(-1.0, min(1.0, left)), max(-1.0, min(1.0, right))

    def _shape_vel(self, vl, vr):
        # velocity path: apply direction inverts + global scale, clamp to the m/s safety limit.
        # (trim/deadband are duty-domain concepts; the Pico PID handles low-speed itself.)
        with _cfg_lock:
            c = dict(CONFIG)
        s = c["speed_scale"]
        vl, vr = vl * s, vr * s
        if c["invert_left"]:
            vl = -vl
        if c["invert_right"]:
            vr = -vr
        return max(-MAX_MPS, min(MAX_MPS, vl)), max(-MAX_MPS, min(MAX_MPS, vr))

    def drive(self, left, right):
        left, right = self._shape(float(left), float(right))
        c = (left + right) / 2.0; d = (left - right) / 2.0          # SHIELD: scale forward part, keep turn
        c *= _shield_scale(1 if c > 0 else (-1 if c < 0 else 0))
        left, right = c + d, c - d
        with self._lock:
            self.left, self.right, self.last_cmd = left, right, time.time()
            self.mode = "duty"
            self.vl = self.vr = 0.0
        PICO.drive(left, right)

    def drive_vel(self, vl, vr):
        vl, vr = self._shape_vel(float(vl), float(vr))
        c = (vl + vr) / 2.0; d = (vl - vr) / 2.0                    # SHIELD: scale forward part, keep turn
        c *= _shield_scale(1 if c > 0 else (-1 if c < 0 else 0))
        vl, vr = c + d, c - d
        with self._lock:
            self.vl, self.vr, self.last_cmd = vl, vr, time.time()
            self.mode = "vel"
            self.left = self.right = 0.0
        PICO.drive_vel(vl, vr)

    def drive_twist(self, v, w):
        # apply direction/scale to the linear term (invert flips forward sense); w passes through.
        with _cfg_lock:
            c = dict(CONFIG)
        v = float(v) * c["speed_scale"]
        if c["invert_left"] and c["invert_right"]:
            v = -v
        v = max(-MAX_MPS, min(MAX_MPS, v))
        v *= _shield_scale(1 if v > 0 else (-1 if v < 0 else 0))    # SHIELD: scale forward, w passes through
        w = float(w)
        with self._lock:
            self.tv, self.tw, self.last_cmd = v, w, time.time()
            self.mode = "twist"
            self.left = self.right = self.vl = self.vr = 0.0
        PICO.drive_twist(v, w)

    def stop(self):
        with self._lock:
            self.left = self.right = 0.0
            self.vl = self.vr = 0.0
            self.tv = self.tw = 0.0
        PICO.stop()

    @property
    def moving(self):
        with self._lock:
            return (self.left != 0.0 or self.right != 0.0 or
                    self.vl != 0.0 or self.vr != 0.0 or
                    self.tv != 0.0 or self.tw != 0.0)


MOTORS = Motors()


def _deadman():
    """Stop the motors if no fresh /drive arrived within DEADMAN_S."""
    while True:
        time.sleep(DEADMAN_S / 2.0)
        if MOTORS.moving and (time.time() - MOTORS.last_cmd) > DEADMAN_S:
            MOTORS.stop()


threading.Thread(target=_deadman, daemon=True).start()


# ------------------------- host telemetry -------------------------
# Sampled in the BACKGROUND every few seconds so /status never runs a subprocess in
# the request path (nmcli's D-Bus call can stall under the service's minimal env).
_cached = {"ssid": None, "temp_c": None}
_cache_lock = threading.Lock()


def _read_ssid():
    try:
        out = subprocess.run(
            ["nmcli", "-t", "-f", "TYPE,NAME", "connection", "show", "--active"],
            capture_output=True, text=True, timeout=4).stdout
        for ln in out.splitlines():
            if ln.startswith("802-11-wireless:"):
                return ln.split(":", 1)[1]
    except Exception:
        pass
    return None


def _read_temp_c():
    """Highest thermal-zone temperature (deg C), best-effort."""
    try:
        best = 0.0
        base = "/sys/class/thermal"
        for z in os.listdir(base):
            p = os.path.join(base, z, "temp")
            if os.path.isfile(p):
                try:
                    best = max(best, int(open(p).read().strip()) / 1000.0)
                except Exception:
                    pass
        return round(best, 1) if best else None
    except Exception:
        return None


def _sampler():
    while True:
        ssid = _read_ssid()
        temp = _read_temp_c()
        with _cache_lock:
            _cached["ssid"], _cached["temp_c"] = ssid, temp
        time.sleep(5.0)


threading.Thread(target=_sampler, daemon=True).start()


def status():
    with MOTORS._lock:
        left, right = MOTORS.left, MOTORS.right
        vl, vr, dmode = MOTORS.vl, MOTORS.vr, MOTORS.mode
        tv, tw = MOTORS.tv, MOTORS.tw
        moving = (left != 0.0 or right != 0.0 or vl != 0.0 or vr != 0.0 or
                  tv != 0.0 or tw != 0.0)   # inline: MOTORS.moving would re-lock (deadlock)
    with _cfg_lock:
        cfg = dict(CONFIG)
    with PICO._lock:
        batt = dict(PICO.battery) if PICO.battery else None
        odom = dict(PICO.odom) if PICO.odom else None
        imu = dict(PICO.imu) if PICO.imu else None
    return {
        "ok": True,
        "left": left,
        "right": right,
        "drive_mode": dmode,
        "vel_sp": {"l": vl, "r": vr},
        "twist_sp": {"v": tv, "w": tw},
        "moving": moving,
        "uptime_s": round(time.monotonic() - START, 1),
        # Battery arrives from the Pico's INA226 once power.py is merged into the fw.
        "battery": batt,
        "odom": odom,
        "imu": imu,
        "wifi": _cached["ssid"],
        "temp_c": _cached["temp_c"],
        "camera": CAM.state(),                     # OAK camera: "on" | "off" | "error: ..."
        "motor": {"ok": PICO.ok, "link": ("pico-usb:" + os.path.basename(PICO.dev)) if PICO.ok else "none"},
        "agent": {"version": AGENT_VERSION, "sha": AGENT_SHA},
        "config": cfg,
        "shield": _shield_status(),
    }


# ------------------------- HTTP -------------------------
# ------------------------- OAK camera (Luxonis MyriadX over USB, via DepthAI 3.x) -------------------------
# Isolated from motors: if depthai/OAK is missing the agent still serves drive + telemetry. Lazy-opened on
# the first viewer (OAK boot ~2-4s), auto-released after CAM_IDLE_RELEASE with no viewer to free USB/power.
CAM_IDLE_RELEASE = 12.0


class OakCamera:
    """One OAK pipeline serving BOTH color (CAM_A -> /stream) and, on demand, colorized stereo DEPTH
    (CAM_B/CAM_C -> /depth). A device can't be opened twice, so depth shares this pipeline: when a
    depth viewer connects (want_depth), the loop rebuilds the pipeline WITH the stereo nodes; when no
    depth viewer remains, it rebuilds color-only to free the extra USB2 bandwidth."""
    def __init__(self):
        self.lock = threading.Lock()
        self.jpeg = None
        self.depth_jpeg = None
        self.depth_raw = None          # last raw stereo depth frame (uint16, mm) HxW
        self.depth_wh = (0, 0)         # (w, h) of the raw depth frame
        self.intr = None               # {"fx","fy","cx","cy","w","h"} for the depth frame, if readable
        self.running = False
        self.want_depth = False
        self.depth_running = False
        self.err = None
        self.w, self.h, self.q = 640, 480, 70
        self.max_mm = 6000
        self.last_view = 0.0
        self.last_depth_view = 0.0

    def ensure(self, w, h, q):
        with self.lock:
            self.last_view = time.monotonic()
            if self.running:
                return True
            self.w, self.h, self.q = w, h, q
            self.running = True
            self.err = None
            threading.Thread(target=self._loop, daemon=True).start()
            return True

    def ensure_depth(self):
        with self.lock:
            now = time.monotonic()
            self.last_view = now; self.last_depth_view = now
            self.want_depth = True
            if not self.running:
                self.running = True; self.err = None
                threading.Thread(target=self._loop, daemon=True).start()
            return True

    def _loop(self):
        try:
            import depthai as dai
            import cv2
            import numpy as np
        except Exception as e:
            with self.lock:
                self.err = "depthai/opencv missing: %s" % e
                self.running = False
            return
        while self.running:
            want_depth = self.want_depth
            try:
                with dai.Pipeline() as pipeline:
                    cam = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
                    outq = cam.requestOutput((self.w, self.h), dai.ImgFrame.Type.BGR888i).createOutputQueue()
                    dq = None
                    if want_depth:
                        left = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
                        right = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
                        stereo = pipeline.create(dai.node.StereoDepth)
                        stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.DENSITY)
                        left.requestOutput((640, 400), dai.ImgFrame.Type.NV12, fps=15).link(stereo.left)
                        right.requestOutput((640, 400), dai.ImgFrame.Type.NV12, fps=15).link(stereo.right)
                        dq = stereo.depth.createOutputQueue()
                    pipeline.start()
                    if want_depth and self.intr is None:
                        # Best-effort read of the depth-aligned (CAM_C) intrinsics for ground projection.
                        # Never let a calib-API mismatch crash the stream loop; fall back to FOV defaults.
                        try:
                            calib = None
                            for getter in ("getDefaultDevice", "getDevice"):
                                fn = getattr(pipeline, getter, None)
                                if fn:
                                    dev_ = fn()
                                    if dev_ is not None:
                                        calib = dev_.readCalibration(); break
                            if calib is not None:
                                K = calib.getCameraIntrinsics(dai.CameraBoardSocket.CAM_C, 640, 400)
                                with self.lock:
                                    self.intr = {"fx": float(K[0][0]), "fy": float(K[1][1]),
                                                 "cx": float(K[0][2]), "cy": float(K[1][2]),
                                                 "w": 640, "h": 400, "src": "calib"}
                        except Exception:
                            pass
                    with self.lock:
                        self.depth_running = want_depth
                    while self.running and self.want_depth == want_depth:   # rebuild if depth need flips
                        f = outq.get()
                        if f is not None:
                            ok, buf = cv2.imencode(".jpg", f.getCvFrame(), [cv2.IMWRITE_JPEG_QUALITY, self.q])
                            if ok:
                                with self.lock:
                                    self.jpeg = buf.tobytes()
                        if dq is not None:
                            dp = dq.tryGet()
                            if dp is not None:
                                fr = dp.getFrame()                       # uint16, millimetres
                                with self.lock:
                                    self.depth_raw = fr.copy()
                                    self.depth_wh = (int(fr.shape[1]), int(fr.shape[0]))
                                d = np.clip(fr.astype(np.float32), 0, self.max_mm)
                                g = (d / self.max_mm * 255.0).astype(np.uint8)
                                vis = cv2.applyColorMap(g, cv2.COLORMAP_JET)
                                vis[d == 0] = (0, 0, 0)
                                ok2, b2 = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 75])
                                if ok2:
                                    with self.lock:
                                        self.depth_jpeg = b2.tobytes()
            except Exception as e:
                with self.lock:
                    self.err = "oak: %s" % e
            with self.lock:
                self.depth_running = False
            if not self.running:
                break
            time.sleep(0.2)                          # brief settle before rebuilding (depth need changed)
        with self.lock:
            self.jpeg = None; self.depth_jpeg = None; self.depth_raw = None
            self.running = False; self.want_depth = False

    def get(self):
        with self.lock:
            self.last_view = time.monotonic()
            return self.jpeg

    def get_depth(self):
        with self.lock:
            now = time.monotonic()
            self.last_view = now; self.last_depth_view = now
            return self.depth_jpeg

    def get_depth_raw(self):
        """Latest raw stereo depth frame (uint16 numpy, mm) — for geometric use, not display."""
        with self.lock:
            now = time.monotonic()
            self.last_view = now; self.last_depth_view = now
            return None if self.depth_raw is None else self.depth_raw

    def meta(self):
        """Depth-frame intrinsics + size. Falls back to OV9282 FOV-derived intrinsics if calibration
        wasn't readable (approximate but fine for an eroded keep-IN geofence)."""
        import math
        with self.lock:
            intr = dict(self.intr) if self.intr else None
            w, h = self.depth_wh if self.depth_wh[0] else (640, 400)
        if intr is None:
            # OAK-D-S2 OV9282 mono: HFOV ~ 80 deg. fx = (w/2)/tan(HFOV/2); assume square pixels.
            hfov = math.radians(float(os.environ.get("OAK_HFOV_DEG", "80.0")))
            fx = (w / 2.0) / math.tan(hfov / 2.0)
            intr = {"fx": fx, "fy": fx, "cx": w / 2.0, "cy": h / 2.0, "w": w, "h": h, "src": "fov-default"}
        intr["max_mm"] = self.max_mm
        return intr

    def release(self):
        with self.lock:
            self.running = False

    def state(self):
        with self.lock:
            if self.running:
                return "on+depth" if self.depth_running else "on"
            return "off" if self.err is None else ("error: " + self.err)


CAM = OakCamera()


def _cam_idle_monitor():
    while True:
        time.sleep(1.0)
        now = time.monotonic()
        if CAM.running and (now - CAM.last_view) > CAM_IDLE_RELEASE:
            CAM.release()
        elif CAM.want_depth and (now - CAM.last_depth_view) > CAM_IDLE_RELEASE:
            with CAM.lock:                           # no depth viewer -> drop to color-only (frees USB2 bw)
                CAM.want_depth = False


threading.Thread(target=_cam_idle_monitor, daemon=True).start()



def _find_lidar():
    """Stable path for the LD19P's CP2102 USB-UART bridge (survives ttyUSBx renumbering)."""
    for p in sorted(glob.glob("/dev/serial/by-id/*CP2102*")):
        return p
    env = os.environ.get("LIDAR_DEV")
    if env and os.path.exists(env):
        return env
    for p in sorted(glob.glob("/dev/ttyUSB*")):
        return p
    return None


class Lidar:
    """2D LiDAR reader -> latest 360-bin range scan (mm, 0 = no return) + spin rate.
    AUTO-DETECTS two devices on open:
      * Slamtec RPLIDAR C1 (C1M1): request/response, 460800 8N1 -- open R/W, DTR low to
        spin the motor, send SCAN (0xA5 0x20), parse 5-byte measurement nodes.
      * LDROBOT LD19P: passive one-way stream, 230400 8N1, 0x54/0x2C 47-byte packets.
    Fully isolated + non-fatal: absent/unplugged device -> present=False, never touches the
    motor/IMU path. Runs in its own daemon thread like PicoLink/OakCamera."""
    HDR, VERLEN, PLEN, PTS = 0x54, 0x2C, 47, 12            # LD19P framing
    TIOCMBIS, TIOCMBIC, TIOCM_DTR = 0x5416, 0x5417, 0x002  # DTR line control (motor)

    def __init__(self):
        self.ok = False
        self.mode = None                 # "c1" | "ld19"
        self.dev = None
        self._fd = None
        self._buf = b""
        self._synced = False             # C1: consumed the scan descriptor yet?
        self._rev_ts = 0.0               # C1: last rotation-start time (for hz)
        self.hz = 0.0
        self.ranges = [0] * 360          # latest distance per integer degree (mm)
        self.inten = [0] * 360
        self._ts = 0.0
        self._lock = threading.Lock()
        threading.Thread(target=self._loop, daemon=True).start()

    def _dtr(self, fd, on):
        try:
            fcntl.ioctl(fd, self.TIOCMBIS if on else self.TIOCMBIC,
                        struct.pack('I', self.TIOCM_DTR))
        except Exception:
            pass

    def _cfg(self, fd, baud):
        a = termios.tcgetattr(fd)
        a[0] = a[1] = a[3] = 0
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[4] = a[5] = baud
        termios.tcsetattr(fd, termios.TCSANOW, a)

    def _probe_c1(self, fd):
        """True if an RPLIDAR answers GET_INFO; leaves it streaming a SCAN."""
        try:
            self._dtr(fd, False)                            # DTR low -> motor runs
            os.write(fd, b'\xA5\x25'); time.sleep(0.1)       # STOP
            termios.tcflush(fd, termios.TCIFLUSH)
            os.write(fd, b'\xA5\x50'); time.sleep(0.15)      # GET_INFO
            buf = b""; t0 = time.time()
            while time.time() - t0 < 0.5:
                r, _, _ = select.select([fd], [], [], 0.2)
                if r:
                    buf += os.read(fd, 256)
                if buf.find(b'\xA5\x5A') >= 0 and len(buf) >= 27:
                    break
            if buf.find(b'\xA5\x5A') < 0:
                return False
            termios.tcflush(fd, termios.TCIFLUSH)
            os.write(fd, b'\xA5\x20')                        # SCAN (standard)
            self._synced = False
            return True
        except Exception:
            return False

    def _open(self):
        dev = _find_lidar()
        if not dev:
            return False
        # try RPLIDAR C1 first (R/W, 460800) ...
        try:
            fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            self._cfg(fd, termios.B460800)
            if self._probe_c1(fd):
                self._fd, self.dev, self.mode, self.ok = fd, dev, "c1", True
                self._buf = b""
                return True
            os.close(fd)
        except Exception:
            pass
        # ... else fall back to an LD19P passive stream (RDONLY, 230400)
        try:
            fd = os.open(dev, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
            self._cfg(fd, termios.B230400)
            self._fd, self.dev, self.mode, self.ok = fd, dev, "ld19", True
            self._buf = b""
            return True
        except Exception:
            self._fd, self.ok = None, False
            return False

    def _loop(self):
        while True:
            if not self.ok and not self._open():
                time.sleep(2.0)
                continue
            try:
                chunk = os.read(self._fd, 4096)
            except BlockingIOError:
                time.sleep(0.002); continue
            except Exception:
                self._close(); time.sleep(1.0); continue
            if not chunk:
                time.sleep(0.002); continue
            data = self._buf + chunk
            if self.mode == "c1":
                self._parse_c1(data)
            else:
                self._parse_ld19(data)

    def _close(self):
        try:
            if self._fd is not None:
                if self.mode == "c1":
                    try:
                        os.write(self._fd, b'\xA5\x25')     # STOP data stream
                    except Exception:
                        pass
                os.close(self._fd)
        except Exception:
            pass
        self._fd = None; self.ok = False; self._synced = False

    def _parse_c1(self, buf):
        # consume the 7-byte scan response descriptor (A5 5A ...) once
        if not self._synced:
            idx = buf.find(b'\xA5\x5A')
            if idx < 0 or len(buf) < idx + 7:
                self._buf = buf[-6:] if len(buf) > 6 else buf
                return
            buf = buf[idx + 7:]
            self._synced = True
        i, n = 0, len(buf)
        got = False
        with self._lock:
            while i <= n - 5:
                b0, b1, b2, b3, b4 = buf[i], buf[i+1], buf[i+2], buf[i+3], buf[i+4]
                if ((b0 & 1) != ((b0 >> 1) & 1)) and (b1 & 1):   # valid 5-byte node
                    if b0 & 1:                                   # S=1 -> new rotation
                        now = time.time()
                        if self._rev_ts:
                            dt = now - self._rev_ts
                            if dt > 0.02:
                                self.hz = 1.0 / dt
                        self._rev_ts = now
                    ang = ((b1 >> 1) | (b2 << 7)) / 64.0         # degrees
                    dmm = (b3 | (b4 << 8)) >> 2                  # q2 -> mm
                    b = int(ang + 0.5) % 360
                    if _in_blind(b) or dmm <= 0:
                        self.ranges[b] = 0; self.inten[b] = 0
                    else:
                        self.ranges[b] = dmm; self.inten[b] = min(b0 >> 2, 255)
                    got = True
                    i += 5
                else:
                    i += 1                                       # resync by 1 byte
            if got:
                self._ts = time.time()
        self._buf = buf[i:]

    def _parse_ld19(self, buf):
        i, n = 0, len(buf)
        while i <= n - self.PLEN:
            if buf[i] == self.HDR and buf[i + 1] == self.VERLEN:
                fr = buf[i:i + self.PLEN]
                spd = fr[2] | (fr[3] << 8)                       # deg/s
                sa = (fr[4] | (fr[5] << 8)) / 100.0              # start angle deg
                ea = (fr[42] | (fr[43] << 8)) / 100.0            # end angle deg
                span = (ea - sa) % 360.0
                with self._lock:
                    self.hz = spd / 360.0
                    for k in range(self.PTS):
                        o = 6 + 3 * k
                        d = fr[o] | (fr[o + 1] << 8)             # mm
                        q = fr[o + 2]                            # intensity
                        ang = (sa + span * k / (self.PTS - 1)) % 360.0
                        b = int(ang + 0.5) % 360
                        if _in_blind(b):                 # LiDAR sees flatbot's own body here -> drop it
                            self.ranges[b] = 0; self.inten[b] = 0
                        else:
                            self.ranges[b] = d; self.inten[b] = q
                    self._ts = time.time()
                i += self.PLEN
            else:
                i += 1
        self._buf = buf[i:] if (n - i) < self.PLEN else b""

    def clearance(self, center_deg, half_deg):
        """Min VALID range (mm) in the sector [center-half, center+half]; 99999 if the sector is
        empty (nothing seen -> clear). Stale/absent handled by the caller."""
        c = int(center_deg) % 360; h = int(half_deg); best = 99999
        with self._lock:
            for k in range(-h, h + 1):
                d = self.ranges[(c + k) % 360]
                if 0 < d < best:
                    best = d
        return best

    def scan(self):
        with self._lock:
            fresh = (time.time() - self._ts) < 1.0
            return {"ok": True, "present": bool(self.ok and fresh),
                    "mode": self.mode,
                    "hz": round(self.hz, 2), "ts": round(self._ts, 3),
                    "n": sum(1 for d in self.ranges if d > 0),
                    "ranges": list(self.ranges), "inten": list(self.inten)}


LIDAR = Lidar()


def _lidar_fresh():
    return bool(LIDAR.ok and (time.time() - LIDAR._ts) < 1.0)


def _shield_scale(fwd_sign):
    """0..1 forward-speed multiplier from the LiDAR shield. Returns 1.0 (pass-through) when disabled,
    when there's no fresh LiDAR (FAIL OPEN so a sensor loss never bricks driving), or when clear.
    Guards ONLY translation in the travel direction; turning-in-place (fwd_sign 0) passes through."""
    if fwd_sign == 0:
        return 1.0
    with _cfg_lock:
        on = CONFIG.get("shield", True); fwd = CONFIG.get("shield_fwd_deg", 0)
        half = CONFIG.get("shield_half_deg", 45)
        stop = CONFIG.get("shield_stop_mm", 250); slow = CONFIG.get("shield_slow_mm", 650)
    if not on or not _lidar_fresh():
        return 1.0
    clr = LIDAR.clearance(fwd if fwd_sign > 0 else fwd + 180, half)
    if clr <= stop:
        return 0.0
    if clr >= slow:
        return 1.0
    return (clr - stop) / float(slow - stop)


def _shield_status():
    with _cfg_lock:
        on = CONFIG.get("shield", True); fwd = CONFIG.get("shield_fwd_deg", 0)
        half = CONFIG.get("shield_half_deg", 45)
        stop = CONFIG.get("shield_stop_mm", 250); slow = CONFIG.get("shield_slow_mm", 650)
    present = _lidar_fresh()
    fclr = LIDAR.clearance(fwd, half) if present else 99999
    rclr = LIDAR.clearance(fwd + 180, half) if present else 99999
    st = "off"
    if on and present:
        m = min(fclr, rclr)
        st = "stop" if m <= stop else ("slow" if m < slow else "clear")
    return {"on": bool(on), "present": present, "state": st,
            "fwd_mm": (fclr if fclr < 99999 else None), "rear_mm": (rclr if rclr < 99999 else None),
            "stop_mm": stop, "slow_mm": slow}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, obj):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _params(self):
        u = urlparse(self.path)
        p = {k: v[0] for k, v in parse_qs(u.query).items()}
        n = int(self.headers.get("Content-Length") or 0)
        if n:
            raw = self.rfile.read(n)
            try:
                b = json.loads(raw.decode() or "{}")
                if isinstance(b, dict):
                    p.update({k: str(v) for k, v in b.items()})
            except Exception:
                pass
        return u.path, p

    def do_GET(self):
        path = urlparse(self.path).path
        if path == "/status":
            self._send(200, status())
        elif path == "/health":
            self._send(200, {"ok": True})
        elif path == "/config":
            with _cfg_lock:
                self._send(200, {"ok": True, "config": dict(CONFIG)})
        elif path == "/imu":
            with PICO._lock:
                im = dict(PICO.imu) if PICO.imu else None
            if im:
                self._send(200, {"ok": True, "present": True,
                                 "heading_deg": im["heading_deg"], "rate_dps": im["rate_dps"]})
            else:
                self._send(200, {"ok": True, "present": False})
        elif path == "/lidar":
            self._send(200, LIDAR.scan())
        elif path == "/snapshot":
            self._snapshot()
        elif path == "/stream":
            self._stream()
        elif path == "/depth":
            self._depth()
        elif path == "/depth_raw":
            self._depth_raw()
        elif path == "/depth_meta":
            self._send(200, {"ok": True, "meta": CAM.meta()})
        elif path == "/depth_keepalive":
            # Cheap: keep the stereo pipeline warm (marks it wanted, resets idle timer) WITHOUT
            # waiting for a frame. A mapping client pings this every few seconds so the OAK builds
            # its pipeline ONCE for the whole session instead of cold-rebuilding per scan (which
            # churns the USB device and can wedge it).
            CAM.ensure_depth()
            self._send(200, {"ok": True, "state": CAM.state()})
        else:
            self._send(404, {"ok": False, "error": "not found"})

    def _camq(self):
        qs = parse_qs(urlparse(self.path).query)
        def g(k, d):
            try:
                return int(qs.get(k, [d])[0])
            except Exception:
                return d
        return g("w", 640), g("h", 480), g("q", 70), g("fps", 12)

    def _snapshot(self):
        w, h, q, fps = self._camq()
        if not CAM.ensure(w, h, q):
            self._send(503, {"ok": False, "error": CAM.err or "camera unavailable"}); return
        jpg = None
        for _ in range(160):                       # wait up to ~8s for OAK boot + first frame
            jpg = CAM.get()
            if jpg:
                break
            time.sleep(0.05)
        if not jpg:
            self._send(503, {"ok": False, "error": CAM.err or "no frame"}); return
        self.send_response(200)
        self.send_header("Content-Type", "image/jpeg")
        self.send_header("Content-Length", str(len(jpg)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(jpg)

    def _stream(self):
        w, h, q, fps = self._camq()
        if not CAM.ensure(w, h, q):
            self._send(503, {"ok": False, "error": CAM.err or "camera unavailable"}); return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache, private")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        period = 1.0 / max(1, min(30, fps))
        last = None
        try:
            for _ in range(160):                   # wait for the first frame before streaming
                if CAM.get():
                    break
                time.sleep(0.05)
            while True:
                jpg = CAM.get()
                if jpg and jpg is not last:
                    last = jpg
                    self.wfile.write(b"--frame\r\n")
                    self.wfile.write(b"Content-Type: image/jpeg\r\n")
                    self.wfile.write(("Content-Length: %d\r\n\r\n" % len(jpg)).encode())
                    self.wfile.write(jpg)
                    self.wfile.write(b"\r\n")
                time.sleep(period)
        except (BrokenPipeError, ConnectionResetError):
            pass                                   # viewer disconnected

    def _depth(self):
        """Colorized stereo-depth MJPEG (OAK CAM_B/CAM_C). Rebuilds the shared pipeline with the
        stereo nodes on the first depth viewer; auto-drops back to color-only when unwatched."""
        _, _, q, fps = self._camq()
        if not CAM.ensure_depth():
            self._send(503, {"ok": False, "error": CAM.err or "camera unavailable"}); return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache, private")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        period = 1.0 / max(1, min(30, fps))
        last = None
        try:
            for _ in range(200):                   # depth needs a pipeline rebuild -> wait a bit longer
                if CAM.get_depth():
                    break
                time.sleep(0.05)
            while True:
                jpg = CAM.get_depth()
                if jpg and jpg is not last:
                    last = jpg
                    self.wfile.write(b"--frame\r\n")
                    self.wfile.write(b"Content-Type: image/jpeg\r\n")
                    self.wfile.write(("Content-Length: %d\r\n\r\n" % len(jpg)).encode())
                    self.wfile.write(jpg)
                    self.wfile.write(b"\r\n")
                time.sleep(period)
        except (BrokenPipeError, ConnectionResetError):
            pass                                   # viewer disconnected

    def _depth_raw(self):
        """One raw stereo-depth frame as a 16-bit PNG (pixel value = millimetres, 0 = invalid).
        For geometry/boundary building; pair with /depth_meta for intrinsics. Not for display."""
        try:
            import cv2
        except Exception as e:
            self._send(503, {"ok": False, "error": "opencv missing: %s" % e}); return
        if not CAM.ensure_depth():
            self._send(503, {"ok": False, "error": CAM.err or "camera unavailable"}); return
        fr = None
        for _ in range(200):                       # depth pipeline rebuild -> wait up to ~10s
            fr = CAM.get_depth_raw()
            if fr is not None:
                break
            time.sleep(0.05)
        if fr is None:
            self._send(503, {"ok": False, "error": CAM.err or "no depth frame"}); return
        ok, buf = cv2.imencode(".png", fr.astype("uint16"))
        if not ok:
            self._send(500, {"ok": False, "error": "png encode failed"}); return
        body = buf.tobytes()
        self.send_response(200)
        self.send_header("Content-Type", "image/png")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("X-Depth-Unit", "mm")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        path, p = self._params()
        if path == "/drive":
            try:
                MOTORS.drive(p.get("left", 0), p.get("right", 0))
                self._send(200, {"ok": True, "left": MOTORS.left, "right": MOTORS.right})
            except Exception as e:
                self._send(400, {"ok": False, "error": str(e)})
        elif path == "/drive_vel":
            try:
                MOTORS.drive_vel(p.get("vl", 0), p.get("vr", 0))
                self._send(200, {"ok": True, "vl": MOTORS.vl, "vr": MOTORS.vr})
            except Exception as e:
                self._send(400, {"ok": False, "error": str(e)})
        elif path == "/drive_twist":
            try:
                MOTORS.drive_twist(p.get("v", 0), p.get("w", 0))
                self._send(200, {"ok": True, "v": MOTORS.tv, "w": MOTORS.tw})
            except Exception as e:
                self._send(400, {"ok": False, "error": str(e)})
        elif path == "/stop":
            MOTORS.stop()
            self._send(200, {"ok": True})
        elif path == "/relay":
            # power-cutoff relay (Pico GP22). Body {on: bool}. ON energizes (cuts on the intended
            # NC wiring); OFF de-energizes (powered). Manual control — auto-cutoff stays firmware-gated.
            on = str(p.get("on", "")).lower() in ("1", "true", "yes", "on")
            ok = PICO.relay(on)
            self._send(200, {"ok": bool(ok), "relay": "on" if on else "off"})
        elif path == "/imu/zero":
            ok = PICO.zero_heading()
            self._send(200, {"ok": bool(ok)})
        elif path == "/config":
            with _cfg_lock:
                for k in CONFIG:
                    if k in p:
                        cur = CONFIG[k]; v = p[k]
                        try:
                            if isinstance(cur, bool):
                                CONFIG[k] = str(v).lower() in ("1", "true", "yes")
                            elif isinstance(cur, (list, dict)):
                                # structured values (e.g. lidar_blind [[lo,hi],...]) arrive as a str via
                                # _params -> json-decode them; type(cur)(str) would shred a list into chars.
                                CONFIG[k] = json.loads(v) if isinstance(v, str) else v
                            else:
                                CONFIG[k] = type(cur)(v)
                        except Exception:
                            pass                      # keep the old value on a bad/unparseable push
                cfg = dict(CONFIG)
            self._send(200, {"ok": True, "config": cfg})
        else:
            self._send(404, {"ok": False, "error": "not found"})


class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True


# ------------------------- direct drive socket (raw TCP, token-gated) -------------------------
def _drive_conn(conn, addr):
    """Handle one drive-socket client: first line = {"token": ...}; then JSON-lines drive commands
    ({"v":..,"w":..} | {"left":..,"right":..} | {"vl":..,"vr":..} | {"stop":true}). Each command refreshes
    the shared deadman, so a dropped link (EOF) or a >1s gap coasts to a safe stop just like the HTTP path."""
    try:
        conn.settimeout(5.0)
        f = conn.makefile("rwb", buffering=0)
        line = f.readline()
        try:
            hs = json.loads(line.decode("utf-8", "ignore").strip() or "{}")
        except Exception:
            hs = {}
        if hs.get("token") != DRIVE_TOKEN:
            try: f.write(b'{"ok":false,"error":"auth"}\n')
            except Exception: pass
            return
        f.write(b'{"ok":true,"agent":"%s"}\n' % AGENT_VERSION.encode())
        conn.settimeout(None)                     # persistent; rely on the deadman + EOF for safety
        while True:
            line = f.readline()
            if not line:                          # EOF -> client gone
                break
            s = line.decode("utf-8", "ignore").strip()
            if not s:
                continue
            try:
                c = json.loads(s)
            except Exception:
                continue
            try:
                if c.get("stop"):
                    MOTORS.stop()
                elif "v" in c or "w" in c:
                    MOTORS.drive_twist(float(c.get("v", 0)), float(c.get("w", 0)))
                elif "left" in c or "right" in c:
                    MOTORS.drive(float(c.get("left", 0)), float(c.get("right", 0)))
                elif "vl" in c or "vr" in c:
                    MOTORS.drive_vel(float(c.get("vl", 0)), float(c.get("vr", 0)))
            except Exception:
                pass
    except Exception:
        pass
    finally:
        try: MOTORS.stop()                        # link dropped -> stop (belt-and-suspenders; deadman also covers)
        except Exception: pass
        try: conn.close()
        except Exception: pass


def _drive_socket_server():
    import socket as _s
    srv = _s.socket(_s.AF_INET, _s.SOCK_STREAM)
    srv.setsockopt(_s.SOL_SOCKET, _s.SO_REUSEADDR, 1)
    try:
        srv.bind(("0.0.0.0", DRIVE_PORT)); srv.listen(4)
    except Exception as e:
        print("flatbot drive-socket: bind %d failed: %r" % (DRIVE_PORT, e), flush=True)
        return
    print("flatbot drive-socket on 0.0.0.0:%d (token-gated)" % DRIVE_PORT, flush=True)
    while True:
        try:
            conn, addr = srv.accept()
        except Exception:
            time.sleep(0.2); continue
        threading.Thread(target=_drive_conn, args=(conn, addr), daemon=True).start()


if __name__ == "__main__":
    threading.Thread(target=_drive_socket_server, daemon=True).start()
    srv = ThreadingHTTPServer((BIND, PORT), Handler)
    print("flatbot_agent %s (sha %s) listening on %s:%d  pico=%s  drive-socket:%d" % (
        AGENT_VERSION, AGENT_SHA, BIND, PORT, PICO.ok, DRIVE_PORT), flush=True)
    srv.serve_forever()
