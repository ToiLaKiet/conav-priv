# esp_at.py -- WiFi power-manager for flatbot via an ESP8285 (ESP-AT firmware) on UART0 (GP0/GP1).
#
# This clone "Pico W" has an ESP8285, NOT a CYW43, so MicroPython's network.WLAN can't see it. We drive it
# with AT commands: join the lab WiFi, run a TCP server, and answer /wake|/sleep|/pstatus so the Orin can be
# powered on/off over WiFi even while it's cut (the RP2040 is upstream of the relay). Pure-serial => no
# native driver that can hard-fault the boot (unlike the CYW43 attempt). Polled from the control loop.
#
# GP0/GP1 are free: the drivetrain talks to the agent over USB CDC, never the hardware UART.
from machine import UART, Pin
import time

try:
    from wifi_config import SSID, PSK, SERVER, TOKEN
except Exception:
    SSID = PSK = SERVER = TOKEN = None


class EspAt:
    def __init__(self, on_wake, on_sleep, status_fn, tx=0, rx=1, port=8200):
        self.on_wake = on_wake
        self.on_sleep = on_sleep
        self.status_fn = status_fn
        self.port = port
        self.ip = None
        self.ready = False
        self._buf = b""
        self._registered = False
        self.u = UART(0, baudrate=115200, tx=Pin(tx), rx=Pin(rx), timeout=200)

    def _at(self, cmd, wait=600, until=b"OK"):
        self.u.read()
        self.u.write(cmd + b"\r\n")
        t = time.ticks_ms(); r = b""
        while time.ticks_diff(time.ticks_ms(), t) < wait:
            d = self.u.read()
            if d:
                r += d
                if until in r or b"ERROR" in r or b"FAIL" in r:
                    break
            else:
                time.sleep_ms(15)
        return r

    def begin(self):
        """Join WiFi + start the TCP server. Returns True on success. Blocking (~5-14s) — call once at boot."""
        if not SSID:
            return False
        self._at(b"ATE0", 400)                                   # echo off (keeps the PSK out of logs)
        self._at(b"AT+CWMODE=1", 600)
        if b"OK" not in self._at(b'AT+CWJAP="%s","%s"' % (SSID, PSK), 14000):
            return False
        ip = self._at(b"AT+CIFSR", 900)
        try:
            i = ip.index(b'STAIP,"') + 7
            self.ip = ip[i:ip.index(b'"', i)].decode()
        except Exception:
            self.ip = None
        self._at(b"AT+CIPMUX=1", 600)
        self._at(b"AT+CIPSERVER=1,%d" % self.port, 800)
        self.ready = bool(self.ip)
        return self.ready

    def register(self):
        """Tell the fleet server our IP (so it can reach us with the Orin off)."""
        if not SERVER or self._registered or not self.ip:
            return
        host = SERVER.split(":")[0]
        port = SERVER.split(":")[1] if ":" in SERVER else "8080"
        body = b'{"ip":"%s","port":%d}' % (self.ip.encode(), self.port)
        req = (b"POST /api/flatbot_pico/register HTTP/1.0\r\nHost: %s\r\n"
               b"Content-Type: application/json\r\nContent-Length: %d\r\n\r\n%s"
               % (host.encode(), len(body), body))
        r = self._at(b'AT+CIPSTART=4,"TCP","%s",%s' % (host.encode(), port.encode()), 5000)
        if b"OK" in r or b"ALREADY CONNECT" in r:
            self._cipsend(4, req)
            self._at(b"AT+CIPCLOSE=4", 800)
            self._registered = True

    def _cipsend(self, link, data):
        self.u.read()
        self.u.write(b"AT+CIPSEND=%d,%d\r\n" % (link, len(data)))
        t = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t) < 1500:       # wait for the '>' prompt
            d = self.u.read()
            if d and b">" in d:
                break
            time.sleep_ms(10)
        self.u.write(data)
        t = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t) < 2500:       # wait for SEND OK
            d = self.u.read()
            if d and (b"SEND OK" in d or b"ERROR" in d):
                break
            time.sleep_ms(10)

    def poll(self):
        """Non-blocking-ish: read UART, handle one complete +IPD request (wake/sleep/status) if present."""
        if not self.ready:
            return
        d = self.u.read()
        if d:
            self._buf += d
        if b"+IPD," not in self._buf or b":" not in self._buf:
            if len(self._buf) > 1400:                            # keep the tail if it's noise
                self._buf = self._buf[-300:]
            return
        try:
            i = self._buf.index(b"+IPD,")
            j = self._buf.index(b":", i)
            link = int(self._buf[i + 5:j].split(b",")[0])
            req = self._buf[j + 1:]
        except Exception:
            self._buf = b""
            return
        authed = (not TOKEN) or ((b"t=" + str(TOKEN).encode()) in req)
        if not authed:
            resp = b'{"ok":false,"error":"auth"}'
        elif b"/wake" in req:
            self.on_wake(); resp = b'{"ok":true,"action":"wake"}'
        elif b"/sleep" in req:
            self.on_sleep(); resp = b'{"ok":true,"action":"sleep"}'
        else:
            import json
            resp = json.dumps(self.status_fn()).encode()
        http = (b"HTTP/1.0 200 OK\r\nContent-Type: application/json\r\n"
                b"Content-Length: %d\r\nConnection: close\r\n\r\n%s" % (len(resp), resp))
        self._cipsend(link, http)
        self._at(b"AT+CIPCLOSE=%d" % link, 600)
        self._buf = b""
