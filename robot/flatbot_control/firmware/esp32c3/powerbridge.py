# powerbridge.py -- flatbot (bot13) WiFi power-manager on a STANDALONE ESP32-C3.
#
# Why a separate ESP32 instead of the Pico's on-board radio: the "Pico W" clone's ESP8285 shares the
# RP2040 rail, so WiFi TX current browns the board out. This C3 has its own regulator + rail, so it can
# hold WiFi and drive the Orin's power relay while the Orin (and everything downstream of the relay) is off.
#
# Talks the exact contract server.py already expects:
#   - on connect, POST /api/flatbot_pico/register  {"ip","port"}      (auth-exempt on the server)
#   - serves an HTTP endpoint on PICO_PORT that the server hits as:
#         POST /wake?t=<TOKEN>    -> Orin ON
#         POST /sleep?t=<TOKEN>   -> Orin OFF   (this board stays up)
#         GET  /pstatus?t=<TOKEN> -> {orin, ip, uptime_s, rssi, registered}
#   token = the fleet X-Token, passed as ?t=... query param.
#
# Physical polarity is set in wifi_config (RELAY_ACTIVE_LOW). wake==Orin-ON regardless of wiring.
# Default at boot = Orin POWERED, so an ESP reset never silently cuts a running Orin.
import network, socket, time, machine, json

try:
    from wifi_config import (WIFI_APS, SERVER, TOKEN, RELAY_PIN, RELAY_ACTIVE_LOW,
                             PICO_PORT, LED_PIN, LED_ACTIVE_LOW, BATT_SDA, BATT_SCL)
except Exception as e:                                   # sane fallbacks so the board still boots to REPL
    print("powerbridge: no/partial wifi_config:", e)
    WIFI_APS = []; SERVER = None; TOKEN = ""
    RELAY_PIN = 7; RELAY_ACTIVE_LOW = False; PICO_PORT = 8200
    LED_PIN = 8; LED_ACTIVE_LOW = True
    BATT_SDA = 3; BATT_SCL = 4          # dedicated 2nd INA226 (avoid strapping pins 2/8/9)
try:
    from wifi_config import RELAY_BOOT_ON     # relay state for the ~3s BEFORE the first server poll
except Exception:
    RELAY_BOOT_ON = True                      # default: keep the Orin powered through a C3 glitch; the server's
                                             # desired state (relay=on/off) takes over on the first poll (~3s)

BOOT_MS = time.ticks_ms()

# ---------------- relay + on-board indicator ----------------
_relay = machine.Pin(RELAY_PIN, machine.Pin.OUT)
try:
    _led = machine.Pin(LED_PIN, machine.Pin.OUT)
except Exception:
    _led = None
_orin = {"on": True}


def set_orin(on):
    """Drive the relay (and mirror on the LED) so the Orin is powered (on=True) or cut (on=False)."""
    on = bool(on)
    _relay.value((0 if on else 1) if RELAY_ACTIVE_LOW else (1 if on else 0))
    if _led is not None:
        _led.value((0 if on else 1) if LED_ACTIVE_LOW else (1 if on else 0))
    _orin["on"] = on


set_orin(RELAY_BOOT_ON)                                  # boot pre-poll default; the SERVER then drives the relay
                                                         # (its persistent relay=on/off) on every poll thereafter

# ---------------- WiFi ----------------
wlan = network.WLAN(network.STA_IF)


def wifi_connect(timeout_ms=15000):
    wlan.active(True)
    if wlan.isconnected():
        return True
    for ap in WIFI_APS:
        ssid, psk = ap[0], (ap[1] if len(ap) > 1 else "")
        try:
            wlan.connect(ssid, psk)
        except Exception as e:
            print("connect err", ssid, e); continue
        t = time.ticks_ms()
        while not wlan.isconnected() and time.ticks_diff(time.ticks_ms(), t) < timeout_ms:
            time.sleep_ms(200)
        if wlan.isconnected():
            print("wifi joined:", ssid, wlan.ifconfig())
            return True
        try:
            wlan.disconnect()
        except Exception:
            pass
    print("wifi: no AP joined")
    return False


def my_ip():
    try:
        return wlan.ifconfig()[0] if wlan.isconnected() else None
    except Exception:
        return None


# ---------------- register with the fleet server ----------------
_reg = {"ok": False, "ts": 0}


def register():
    ip = my_ip()
    if not SERVER or not ip:
        return False
    host = SERVER.split(":")[0]
    port = int(SERVER.split(":")[1]) if ":" in SERVER else 8080
    body = json.dumps({"ip": ip, "port": PICO_PORT})
    req = ("POST /api/flatbot_pico/register HTTP/1.0\r\nHost: %s\r\n"
           "Content-Type: application/json\r\nContent-Length: %d\r\nConnection: close\r\n\r\n%s"
           % (host, len(body), body))
    s = None
    try:
        ai = socket.getaddrinfo(host, port)[0][-1]
        s = socket.socket(); s.settimeout(4)
        s.connect(ai); s.send(req.encode()); s.recv(256)
        _reg["ok"] = True; _reg["ts"] = time.ticks_ms()
        print("registered ip", ip, "->", SERVER)
        return True
    except Exception as e:
        print("register err:", e); _reg["ok"] = False; return False
    finally:
        if s:
            try: s.close()
            except Exception: pass


# ---------------- status ----------------
def status():
    rssi = None
    try:
        if wlan.isconnected():
            rssi = wlan.status("rssi")
    except Exception:
        pass
    return {"ok": True, "orin": _orin["on"], "ip": my_ip(),
            "uptime_s": time.ticks_diff(time.ticks_ms(), BOOT_MS) // 1000,
            "rssi": rssi, "registered": _reg["ok"], "id": "bot13"}


# ---------------- battery: dedicated 2nd INA226 on the ESP32's own I2C ----------------
# Lets the fleet read the pack even when the Jetson (and the Pico's INA226) are OFF. SOC from the
# RESTED pack voltage (peak-hold + slow decay) so motor-load sag doesn't make it under-read — ported
# from firmware/power.py. 3S Li-ion. Sign: +current = discharge.
_OCV = ((12.60, 100), (12.30, 90), (12.00, 80), (11.79, 70), (11.61, 60), (11.40, 50),
        (11.19, 40), (11.01, 30), (10.80, 20), (10.50, 10), (10.20, 5), (9.00, 0))
_INA_CAL = 2560                 # 0.00512/(1mA*2mR); matches power.py (R_SHUNT 2mR, CURRENT_LSB 1mA)
_CUR_LSB = 0.001
_VREST_DECAY = 0.0012           # V/s max fall of the rested-V estimate
_UV_CUT = 9.3
_UV_WARN = 10.2
_batt = {"ok": False, "addr": None, "i2c": None, "v": None, "a": None, "soc": None,
         "vrest": 0.0, "seeded": False, "t": 0}


def _batt_soc_from_v(v):
    if v >= _OCV[0][0]:
        return 1.0
    if v <= _OCV[-1][0]:
        return 0.0
    for i in range(len(_OCV) - 1):
        vh, sh = _OCV[i]; vl, sl = _OCV[i + 1]
        if vl <= v <= vh:
            return (sl + (v - vl) / (vh - vl) * (sh - sl)) / 100.0
    return 0.5


def batt_init():
    try:
        i2c = machine.SoftI2C(scl=machine.Pin(BATT_SCL), sda=machine.Pin(BATT_SDA), freq=400_000)
    except Exception as e:
        print("batt i2c init err:", e); return
    _batt["i2c"] = i2c
    addr = None
    try:
        for a in i2c.scan():
            if 0x40 <= a <= 0x4F:
                try:
                    d = i2c.readfrom_mem(a, 0xFE, 2)         # MFR-ID reg == 0x5449 ('TI')
                    if ((d[0] << 8) | d[1]) == 0x5449:
                        addr = a; break
                except Exception:
                    pass
    except Exception as e:
        print("batt scan err:", e); return
    _batt["addr"] = addr
    if addr is None:
        print("INA226 (batt) not found on ESP32 I2C (SDA=%d SCL=%d)" % (BATT_SDA, BATT_SCL)); return
    try:
        i2c.writeto_mem(addr, 0x00, bytes((0x45, 0x27)))     # config: avg=16, shunt+bus continuous
        i2c.writeto_mem(addr, 0x05, bytes(((_INA_CAL >> 8) & 0xFF, _INA_CAL & 0xFF)))
        _batt["ok"] = True
        print("INA226 (batt) ready @0x%02x" % addr)
    except Exception as e:
        print("INA226 init err:", e)


def batt_read():
    if not _batt["ok"]:
        return
    i2c, a = _batt["i2c"], _batt["addr"]
    now = time.ticks_ms()
    dt = (time.ticks_diff(now, _batt["t"]) / 1000.0) if _batt["t"] else 0.0
    _batt["t"] = now
    try:
        bv = i2c.readfrom_mem(a, 0x02, 2)                     # bus voltage, 1.25 mV/LSB
        v = ((bv[0] << 8) | bv[1]) * 1.25e-3
        cr = i2c.readfrom_mem(a, 0x04, 2)                     # current (signed)
        cur = (cr[0] << 8) | cr[1]
        if cur & 0x8000:
            cur -= 65536
        _batt["v"] = v; _batt["a"] = cur * _CUR_LSB
    except Exception as e:
        print("batt read err:", e); return
    if not _batt["seeded"]:
        _batt["vrest"] = v; _batt["seeded"] = True
    if v > _batt["vrest"]:
        _batt["vrest"] = v
    else:
        _batt["vrest"] -= _VREST_DECAY * dt
        if _batt["vrest"] < v:
            _batt["vrest"] = v
    soc = _batt_soc_from_v(_batt["vrest"])
    if v <= _UV_CUT + 0.4:               # loaded voltage near cutoff -> nearly empty regardless of rested est
        soc = min(soc, 0.03)
    elif v <= _UV_WARN:
        soc = min(soc, 0.12)
    _batt["soc"] = max(0.0, min(1.0, soc))


# ---------------- IMU: MPU-6050 on the SAME ESP32 I2C bus (0x68) — redundant heading source ----------------
# Shares SDA=BATT_SDA / SCL=BATT_SCL with the INA226 (different address, so both live on one bus). Gives the
# fleet a heading even when the Pico's IMU drops (its I2C is flaky) or the Orin is off. Yaw = integrated gyro-Z
# with a boot bias-cal + ZUPT auto-null. Sign/offset are mount-dependent (uncalibrated) — the consumer aligns.
_imu = {"ok": False, "i2c": None, "addr": None, "bias": 0.0, "heading": 0.0, "rate": 0.0,
        "t": 0, "win": []}


def _read_gz_raw(i2c, a):
    d = i2c.readfrom_mem(a, 0x47, 2)                          # GYRO_ZOUT (signed, big-endian)
    v = (d[0] << 8) | d[1]
    return v - 65536 if v & 0x8000 else v


def imu_init(i2c=None):
    if i2c is None:
        try:
            i2c = machine.SoftI2C(scl=machine.Pin(BATT_SCL), sda=machine.Pin(BATT_SDA), freq=400_000)
        except Exception as e:
            print("imu i2c init err:", e); return
    _imu["i2c"] = i2c
    try:
        addr = None
        for a in (0x68, 0x69):
            try:
                if i2c.readfrom_mem(a, 0x75, 1)[0] == 0x68:  # WHO_AM_I == 0x68
                    addr = a; break
            except Exception:
                pass
        if addr is None:
            print("MPU-6050 not found on ESP32 I2C (SDA=%d SCL=%d)" % (BATT_SDA, BATT_SCL)); return
        _imu["addr"] = addr
        i2c.writeto_mem(addr, 0x6B, b"\x00")                  # wake (clear sleep)
        time.sleep_ms(50)
        i2c.writeto_mem(addr, 0x1A, b"\x03")                  # DLPF ~44 Hz
        i2c.writeto_mem(addr, 0x1B, b"\x00")                  # gyro FS ±250 dps (131 LSB/°/s)
        s = 0; n = 60                                         # boot gyro-Z bias cal (keep the bot STILL)
        for _ in range(n):
            s += _read_gz_raw(i2c, addr); time.sleep_ms(5)
        _imu["bias"] = s / n
        _imu["ok"] = True
        print("MPU-6050 (C3) ready @0x%02x bias=%.1f" % (addr, _imu["bias"]))
    except Exception as e:
        print("MPU init err:", e)


def imu_read():
    if not _imu["ok"]:
        return
    i2c, a = _imu["i2c"], _imu["addr"]
    now = time.ticks_ms()
    dt = (time.ticks_diff(now, _imu["t"]) / 1000.0) if _imu["t"] else 0.0
    _imu["t"] = now
    try:
        raw = _read_gz_raw(i2c, a)
    except Exception as e:
        print("imu read err:", e); _imu["ok"] = False; return
    # ZUPT: while genuinely still, pull the bias toward the resting mean (kills slow heading drift)
    w = _imu["win"]; w.append(raw)
    if len(w) > 40:
        w.pop(0)
    if len(w) >= 40 and (max(w) - min(w)) < 130:
        _imu["bias"] += 0.05 * (sum(w) / len(w) - _imu["bias"])
    gz = (raw - _imu["bias"]) / 131.0                         # deg/s
    _imu["rate"] = gz
    if 0.0 < dt < 1.0:
        _imu["heading"] = (_imu["heading"] + gz * dt) % 360.0


# ---------------- command poll (firewall-friendly: WE reach out to the server) ----------------
# The lab VLAN blocks the server from reaching us inbound, so instead of serving we POLL the server for a
# queued wake/sleep command (GET is auth-exempt on the server; we still pass ?t=TOKEN). We piggyback our
# state on the same request, so /api/flatbot_pico stays fresh without a separate register.
POLL_MS = 3000


def poll_once():
    ip = my_ip()
    if not SERVER or not ip:
        return None
    host = SERVER.split(":")[0]
    port = int(SERVER.split(":")[1]) if ":" in SERVER else 8080
    rssi = ""
    try:
        rssi = str(wlan.status("rssi"))
    except Exception:
        pass
    up = time.ticks_diff(time.ticks_ms(), BOOT_MS) // 1000
    path = ("/api/flatbot_pico/poll?t=%s&ip=%s&orin=%d&rssi=%s&up=%d&relay=%s"
            % (TOKEN, ip, 1 if _orin["on"] else 0, rssi, up, "on" if _orin["on"] else "off"))
    if _batt["ok"] and _batt["v"] is not None:            # report pack even when the Jetson is off
        path += "&vbat=%.2f&ibat=%.2f&soc=%d" % (_batt["v"], _batt["a"] or 0.0, round(_batt["soc"] * 100))
    if _imu["ok"]:                                        # redundant heading (works when the Pico IMU is down)
        path += "&heading=%.1f&rate=%.2f" % (_imu["heading"], _imu["rate"])
    bus = _batt.get("i2c") or _imu.get("i2c")             # live I2C scan (debug wiring from /api/flatbot_pico)
    if bus is not None:
        try:
            path += "&i2c=" + ",".join("%02x" % a for a in bus.scan())
        except Exception:
            path += "&i2c=err"
    req = ("GET %s HTTP/1.0\r\nHost: %s\r\nConnection: close\r\n\r\n" % (path, host))
    s = None
    try:
        ai = socket.getaddrinfo(host, port)[0][-1]
        s = socket.socket(); s.settimeout(5)
        s.connect(ai); s.send(req.encode())
        raw = b""
        while True:
            d = s.recv(256)
            if not d:
                break
            raw += d
            if len(raw) > 2048:
                break
        body = raw.split(b"\r\n\r\n", 1)[1] if b"\r\n\r\n" in raw else b""
        try:
            j = json.loads(body)
        except Exception:
            return None
        _reg["ok"] = True; _reg["ts"] = time.ticks_ms()
        return j                                          # full reply: has both the transient cmd and the desired relay state
    except Exception as e:
        print("poll err:", e); return None
    finally:
        if s:
            try: s.close()
            except Exception: pass


def main():
    for _ in range(3):
        if wifi_connect():
            break
        time.sleep_ms(500)
    register()                                           # one-shot IP report; liveness thereafter via poll
    batt_init()                                           # dedicated 2nd INA226 (best-effort)
    imu_init(_batt["i2c"])                                # MPU-6050 on the SAME bus (best-effort, redundant heading)
    print("powerbridge polling %s every %dms" % (SERVER, POLL_MS))
    _imu_retry = 0
    while True:
        if not wlan.isconnected():
            wifi_connect()
        batt_read()
        if not _imu["ok"]:                                # MPU wired after boot / was not ready -> re-scan ~every 30s
            _imu_retry += 1
            if _imu_retry >= 10:                          # 10 * POLL_MS(3s) = 30s
                _imu_retry = 0; imu_init(_batt["i2c"])
        j = poll_once()
        if j is not None:
            # SERVER IS AUTHORITATIVE: mirror the persistent desired relay state on EVERY poll (idempotent).
            # This is why a sleep now sticks — the C3 no longer defaults to powering the Orin on; it applies
            # whatever the server currently wants. (The transient cmd is still honoured for immediate logging.)
            want = j.get("relay")
            cmd = j.get("cmd")
            if cmd == "wake":
                print("cmd wake -> Orin ON")
            elif cmd == "sleep":
                print("cmd sleep -> Orin OFF")
            if want == "on" and not _orin["on"]:
                print("relay desired ON -> Orin ON"); set_orin(True)
            elif want == "off" and _orin["on"]:
                print("relay desired OFF -> Orin OFF"); set_orin(False)
        # sample the IMU FAST during the inter-poll wait so yaw integrates with small dt (a single read
        # every 3s can't integrate heading — dt would be rejected). ~50 Hz for POLL_MS, then loop to re-poll.
        t = 0
        while t < POLL_MS:
            imu_read()
            time.sleep_ms(20)
            t += 20
