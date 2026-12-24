# wifi_mgr.py -- Pico W WiFi power-manager for flatbot.
#
# The Pico W is powered UPSTREAM of the power relay, so it stays alive when the Orin is cut. This module
# connects it to the lab WiFi (creds in wifi_config.py, provisioned separately -- NOT in the repo),
# registers its IP with the fleet server, and serves a tiny NON-BLOCKING HTTP endpoint so the Orin can be
# woken/slept over WiFi even while it is powered off (the USB link to the agent is dead then). It is polled
# from the drivetrain control loop; every socket op is non-blocking so it never stalls the 100 Hz loop.
#
#   GET  /pstatus[?t=TOKEN]   -> {ok, relay, v, soc, ip}
#   POST /wake?t=TOKEN        -> de-energize relay (Orin ON)
#   POST /sleep?t=TOKEN       -> energize relay (Orin OFF)
import network, socket, time, json

try:
    from wifi_config import SSID, PSK, SERVER, TOKEN     # provisioned on-device, not committed
except Exception:
    SSID = PSK = SERVER = TOKEN = None

PORT = 8200


class WifiMgr:
    def __init__(self, on_wake, on_sleep, status_fn):
        self.on_wake = on_wake        # () -> power Orin ON  (de-energize relay)
        self.on_sleep = on_sleep      # () -> cut Orin       (energize relay)
        self.status_fn = status_fn    # () -> dict for /pstatus
        self.ip = None
        self._wlan = None
        self._sock = None
        self._last_try = 0
        self._registered = False
        if SSID:
            try:
                self._wlan = network.WLAN(network.STA_IF)
                self._wlan.active(True)
                self._wlan.connect(SSID, PSK)
                self._last_try = time.ticks_ms()
            except Exception:
                self._wlan = None

    def _ensure_server(self):
        if self._sock is not None:
            return
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind(("0.0.0.0", PORT)); s.listen(1); s.setblocking(False)
            self._sock = s
        except Exception:
            self._sock = None

    def _register(self):
        # tell the fleet server our IP so it can reach us with the Orin off
        if not SERVER or self._registered or not self.ip:
            return
        try:
            host = SERVER.split(":")[0]
            port = int(SERVER.split(":")[1]) if ":" in SERVER else 8080
            body = json.dumps({"ip": self.ip, "port": PORT}).encode()
            c = socket.socket(); c.settimeout(2)
            c.connect((host, port))
            hdr = ("POST /api/flatbot_pico/register HTTP/1.0\r\nHost: %s\r\n"
                   "Content-Type: application/json\r\nContent-Length: %d\r\n\r\n" % (host, len(body)))
            c.send(hdr.encode() + body)
            try: c.recv(64)
            except Exception: pass
            c.close(); self._registered = True
        except Exception:
            pass

    def poll(self):
        """Call frequently from the control loop; fully non-blocking."""
        if self._wlan is None:
            return
        if self._wlan.isconnected():
            if self.ip is None:
                self.ip = self._wlan.ifconfig()[0]
                self._ensure_server(); self._register()
            self._serve_once()
        elif time.ticks_diff(time.ticks_ms(), self._last_try) > 5000:
            self.ip = None; self._registered = False
            try: self._wlan.connect(SSID, PSK)
            except Exception: pass
            self._last_try = time.ticks_ms()

    def _serve_once(self):
        if self._sock is None:
            return
        try:
            cl, _ = self._sock.accept()          # non-blocking: OSError/EAGAIN when nothing pending
        except OSError:
            return
        try:
            cl.settimeout(0.4)
            req = cl.recv(400).decode()
            authed = (not TOKEN) or (("t=" + str(TOKEN)) in req)
            if not authed:
                resp = {"ok": False, "error": "auth"}
            elif "/wake" in req:
                self.on_wake(); resp = {"ok": True, "action": "wake"}
            elif "/sleep" in req:
                self.on_sleep(); resp = {"ok": True, "action": "sleep"}
            else:
                resp = self.status_fn()
            body = json.dumps(resp)
            cl.send(("HTTP/1.0 200 OK\r\nContent-Type: application/json\r\n"
                     "Content-Length: %d\r\nConnection: close\r\n\r\n%s" % (len(body), body)).encode())
        except Exception:
            pass
        finally:
            try: cl.close()
            except Exception: pass
