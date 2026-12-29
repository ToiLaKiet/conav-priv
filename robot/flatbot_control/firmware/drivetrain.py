# main.py - RP2040 (Pico) motor + encoder co-processor firmware
# New-chassis drivetrain: 2x GA25-371 motors on DRV8871 drivers, quadrature encoders.
# Talks to a Jetson Orin Nano over UART: Orin sends velocity/twist commands,
# Pico closes a per-wheel velocity PID loop and streams wheel odometry back.
#
# VERIFIED PINOUT (2026-08-25, new Pico, MicroPython v1.28.0):
#   Left  motor  DRV8871 IN1=GP2 (pin4)  IN2=GP3 (pin5)
#   Left  encoder A=GP10 (pin14) B=GP11 (pin15)
#   Right motor  DRV8871 IN1=GP14 (pin19) IN2=GP15 (pin20)
#   Right encoder A=GP12 (pin16) B=GP13 (pin17)
#   Encoders powered from 5V (VBUS pin40), each A/B via ~3.3k series R.
#   UART0 to Orin: TX=GP0 (pin1)  RX=GP1 (pin2)
#
# Serial protocol (ASCII, newline-terminated) -- see handle_line() for the full list.

import machine
import time
from machine import Pin, PWM, UART, I2C
from array import array

# ----------------------------------------------------------------------------
# CONFIG
# ----------------------------------------------------------------------------
PWM_FREQ      = 20_000        # 20 kHz -> inaudible
CONTROL_HZ    = 100           # velocity PID rate
TELEM_HZ      = 50            # odometry stream rate
CMD_TIMEOUT_MS= 500           # safety: stop motors if no command within this window

# --- slow-drive: these geared motors need a brief stiction-breaking KICK to start
#     from rest, then a MIN_DUTY floor so a low command keeps them rolling instead
#     of stalling (empirical on flatbot: 0.25 stalled, 0.35 rolled; start >=~0.6). ---
MIN_DUTY      = 0.60          # sustaining floor for a moving wheel (LOADED threshold on flatbot:
                              # measured CV 6% @0.60 = clean rolling; <0.55 stalls -> kick/stall
                              # limit-cycle stutter ("run-stop-run"). 0.60 is the smooth open-loop
                              # floor. For slower-but-smooth crawl, use closed-loop velocity (V) mode.)
KICK_DUTY     = 0.70          # stiction-breaking pulse magnitude (from rest)
KICK_TICKS    = int(0.18 * CONTROL_HZ)   # kick duration ~180 ms
STALL_TICKS   = int(0.12 * CONTROL_HZ)   # commanded-but-not-moving this long -> re-kick

# --- soft-start: slew-limit the applied duty so acceleration and (especially)
#     reversals don't slam the shared pack with a current spike big enough to
#     brown out the Orin. Stops stay instant (removing drive lowers current).
#     Reversals are forced through zero so we never step +full -> -full in one tick.
SLEW_UP       = 1.0 / (0.20 * CONTROL_HZ)        # normal accel: 0 -> full in ~200 ms
SLEW_DOWN     = 1.0 / (0.05 * CONTROL_HZ)        # decel / reversal step (fast, lowers current)
KICK_SLEW     = KICK_DUTY / (0.03 * CONTROL_HZ)  # kick inrush spread over ~30 ms (still breaks stiction)

# --- geometry / calibration (TODO: confirm with counts-per-rev calibration) ---
WHEEL_DIA_M   = 0.065         # 65 mm wheels
WHEEL_CIRC_M  = 3.14159265 * WHEEL_DIA_M
TRACK_WIDTH_M = 0.220         # EFFECTIVE track (CALIBRATED 2026-08-28 via IMU): commanded w=2.0 only gave
                             # 1.35 rad/s actual (wheels scrub/slip in-place -> robot rotates slower than
                             # wheel speed implies -> looks like a wider track). 0.15*(2.0/1.35)=0.22 makes
                             # commanded w ~= actual rotation in the teleop range (w<=2.0). Physical track is
                             # ~0.13-0.15m; the extra compensates rotational slip. Slightly off at w extremes.
COUNTS_PER_REV= 2024.0        # CALIBRATED 2026-08-28 (v2): straight 100cm run w/ heading-hold, 9019 counts =
                             #   91 cm measured -> M_PER_COUNT = 0.91/9019 = 0.0001009 m/count -> CPR =
                             #   WHEEL_CIRC/M_PER_COUNT. (Supersedes the noisier 20cm run's 1782.)
M_PER_COUNT   = WHEEL_CIRC_M / COUNTS_PER_REV

MAX_WHEEL_MPS = 0.32         # clamp + KFF scale = TRUE full-duty top speed. CORRECTED 2026-08-28: prior
                             # 0.40 was latency-inflated; measured (Δcounts/measured-dt) max ~0.30 m/s
                             # (2850 c/s), fresh-charge a bit higher -> 0.32. KFF=1/0.32 gives full duty ~0.30.

# --- per-wheel PID + feedforward (start conservative, tune live) ---
KP = 0.6
KI = 2.5
KD = 0.0
KFF = 1.0 / MAX_WHEEL_MPS    # feedforward: duty ~= KFF * v_setpoint
I_CLAMP = 0.6               # anti-windup on the integral's duty contribution

# --- IMU heading-hold (twist mode, w~=0): keep a straight line despite wheel mismatch ---
# Corrective yaw rate w_cmd = -(HOLD_KP*heading_err_deg + HOLD_KD*yaw_rate_dps); fed back as a
# differential on the two wheel-velocity setpoints. Only active when driving ~straight.
HOLD_KP    = 0.06          # rad/s of correction per degree of heading error
HOLD_KI    = 0.04          # rad/s per (deg*s) of accumulated error -> nulls the steady offset
HOLD_KD    = 0.008         # rad/s per deg/s of yaw rate (damping)
HOLD_I_CLAMP = 10.0        # anti-windup: |integral| (deg*s) cap -> contribution capped ~HOLD_KI*10=0.4 rad/s
HOLD_W_MAX = 1.0           # clamp on corrective yaw rate (rad/s)
W_EPS      = 0.05          # |commanded w| below this == "going straight" -> engage heading-hold
HOLD_SIGN  = 1.0           # flatbot's MPU yaw is mirrored vs the twist convention (cf straight_steer_sign
                           # = -1 on the server); +1 corrects here. Flip to -1 if it curves/spins away.

# --- direction conventions (from bring-up: right is mirror-mounted) ---
# Set so that a POSITIVE velocity command drives the robot FORWARD and
# produces POSITIVE measured odometry on BOTH wheels. Verify live and flip if needed.
LEFT_MOTOR_INVERT  = False
RIGHT_MOTOR_INVERT = False
LEFT_ENC_SIGN      = +1
RIGHT_ENC_SIGN     = +1     # flatbot: both wheels drive fwd; right enc counts + for fwd (was -1 on the bench rig)

# --- power-cutoff RELAY (Pico W GP22 -> opto/MOSFET load switch on the Orin rail) ---
# ACTIVE-LOW module: GP22 LOW = energized (relay ON), HIGH = off. Boot-safe: driven HIGH (off) at start
# so a Pico reset/crash never cuts power. Wire the Orin through the relay's NC contacts so de-energized =
# powered, and power the Pico UPSTREAM of the relay so it survives a cut. RELAY_AUTOCUT stays False until
# that wiring is in place — with it False the low-voltage guard hibernates but never trips the relay.
RELAY_PIN        = 22
RELAY_ACTIVE_LOW = True
# WIRING (user, 2026-09-09): relay ENERGIZED = Orin POWERED (NO contacts). So the Pico must HOLD the relay
# energized to keep the Orin on; DE-energizing cuts it. NOT fail-safe (a Pico crash/deepsleep -> Hi-Z ->
# de-energized -> Orin cut) -- acceptable now that WiFi (the crash source) is off.
RELAY_ENERGIZE_TO_POWER = True
RELAY_AUTOCUT    = True     # at the low-voltage threshold, cut the Orin (de-energize) + hold; auto-restore on charge.
relay = None               # Pin, created in main()
wifi = None                # WifiMgr, created in main()
WIFI_ENABLED     = False    # OFF until the CYW43 radio works (this board's WiFi fails to start); the whole
                           # WiFi path is skipped so a bad radio can't take down the motor loop.


def _set_relay(energize):
    """Low-level: energize=True drives the coil (GP22 to its active level), False de-energizes."""
    global relay
    if relay is None:
        return
    if RELAY_ACTIVE_LOW:
        relay.value(0 if energize else 1)
    else:
        relay.value(1 if energize else 0)


def _orin(on):
    """High-level Orin power: on=True -> Orin POWERED, on=False -> Orin CUT. Maps through the wiring:
    with RELAY_ENERGIZE_TO_POWER the coil is energized to power the Orin; otherwise (NC) it's the reverse."""
    _set_relay(on if RELAY_ENERGIZE_TO_POWER else (not on))


def _orin_is_on():
    """True if the relay is currently in the Orin-POWERED state."""
    if relay is None:
        return True
    energized = (relay.value() == 0) if RELAY_ACTIVE_LOW else (relay.value() == 1)
    return energized if RELAY_ENERGIZE_TO_POWER else (not energized)

# ----------------------------------------------------------------------------
# ENCODERS  --  allocation-free x4 quadrature in hard IRQs
# ----------------------------------------------------------------------------
# Transition lookup: index = (prev_state<<2)|cur_state, state=(A<<1)|B
_TBL = (0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0)

# fixed-size int arrays -> item read/write of small ints does NOT allocate,
# so these are safe to touch inside a hard IRQ. Folded to 0 every control tick,
# so values stay tiny (well within smallint range) -> never promote to bigint.
_cnt = array('i', [0, 0])    # [left, right] counts since last fold
_st  = array('i', [0, 0])    # last 2-bit state per wheel

_LA = _LB = _RA = _RB = None  # pin objects (set in setup)

@micropython.native
def _cb_left(pin):
    cur = (_LA.value() << 1) | _LB.value()
    _cnt[0] += _TBL[(_st[0] << 2) | cur]
    _st[0] = cur

@micropython.native
def _cb_right(pin):
    cur = (_RA.value() << 1) | _RB.value()
    _cnt[1] += _TBL[(_st[1] << 2) | cur]
    _st[1] = cur

def setup_encoders():
    global _LA, _LB, _RA, _RB
    _LA = Pin(10, Pin.IN, Pin.PULL_UP)
    _LB = Pin(11, Pin.IN, Pin.PULL_UP)
    _RA = Pin(12, Pin.IN, Pin.PULL_UP)
    _RB = Pin(13, Pin.IN, Pin.PULL_UP)
    _st[0] = (_LA.value() << 1) | _LB.value()
    _st[1] = (_RA.value() << 1) | _RB.value()
    trig = Pin.IRQ_RISING | Pin.IRQ_FALLING
    _LA.irq(_cb_left,  trig, hard=True)
    _LB.irq(_cb_left,  trig, hard=True)
    _RA.irq(_cb_right, trig, hard=True)
    _RB.irq(_cb_right, trig, hard=True)

def fold_counts():
    """Atomically read & zero the IRQ counters. Returns (dleft, dright) with sign applied."""
    s = machine.disable_irq()
    dl = _cnt[0]; dr = _cnt[1]
    _cnt[0] = 0; _cnt[1] = 0
    machine.enable_irq(s)
    return dl * LEFT_ENC_SIGN, dr * RIGHT_ENC_SIGN

# ----------------------------------------------------------------------------
# MOTORS  --  DRV8871 (IN1/IN2 PWM, no separate logic supply)
# ----------------------------------------------------------------------------
class Motor:
    def __init__(self, in1, in2, invert=False):
        self.a = PWM(Pin(in1)); self.a.freq(PWM_FREQ)
        self.b = PWM(Pin(in2)); self.b.freq(PWM_FREQ)
        self.invert = invert
        self._kick = 0            # kick ticks remaining
        self._stopped = True      # was the motor at rest last tick?
        self._out = 0.0           # signed duty currently applied to the pins (slew state)
        self.coast()

    def _slew(self, tgt):
        # Move self._out toward signed target tgt by a rate-limited step, so the
        # motor current can't jump. Reversals are forced through zero.
        out = self._out
        if out != 0.0 and (tgt >= 0) != (out >= 0):
            # sign flip -> bleed toward zero first, don't cross this tick
            if out > 0: out = out - SLEW_DOWN if out > SLEW_DOWN else 0.0
            else:       out = out + SLEW_DOWN if -out > SLEW_DOWN else 0.0
        else:
            diff = tgt - out
            if diff > 0:                                   # accelerating
                up = KICK_SLEW if self._kick > 0 else SLEW_UP
                if diff > up: diff = up
            elif -diff > SLEW_DOWN:                        # decelerating
                diff = -SLEW_DOWN
            out += diff
        self._out = out
        return out

    def _apply(self, out):
        if out >= 0:
            u = int(out * 65535); self.a.duty_u16(u); self.b.duty_u16(0)
        else:
            u = int(-out * 65535); self.a.duty_u16(0); self.b.duty_u16(u)

    def drive(self, duty):
        # duty in [-1, 1]. fwd: IN1=PWM,IN2=0 ; rev: IN1=0,IN2=PWM
        if self.invert:
            duty = -duty
        if duty > 1.0: duty = 1.0
        elif duty < -1.0: duty = -1.0
        if duty == 0.0:
            self.coast()
            return
        # kickstart from rest, then floor -- see MIN_DUTY/KICK_* config
        if self._stopped:
            self._kick = KICK_TICKS
            self._stopped = False
        mag = abs(duty)
        if self._kick > 0:
            self._kick -= 1
            if mag < KICK_DUTY:
                mag = KICK_DUTY
        elif mag < MIN_DUTY:
            mag = MIN_DUTY
        tgt = mag if duty >= 0 else -mag
        self._apply(self._slew(tgt))       # rate-limited toward target (soft-start)

    def coast(self):
        self._kick = 0
        self._stopped = True
        self._out = 0.0                    # drop drive -> lowers current, safe to do instantly
        self.a.duty_u16(0); self.b.duty_u16(0)

# ----------------------------------------------------------------------------
# PID (per wheel, velocity control with feedforward + anti-windup)
# ----------------------------------------------------------------------------
class PID:
    def __init__(self):
        self.i = 0.0
        self.prev_err = 0.0
        self.setpoint = 0.0   # m/s

    def reset(self):
        self.i = 0.0
        self.prev_err = 0.0

    def update(self, meas, dt):
        sp = self.setpoint
        if sp == 0.0:
            # commanded stop -> bleed integrator, coast
            self.i *= 0.5
            return 0.0
        err = sp - meas
        self.i += err * dt
        # anti-windup: clamp the integral's *duty* contribution
        if KI * self.i > I_CLAMP:   self.i = I_CLAMP / KI
        elif KI * self.i < -I_CLAMP: self.i = -I_CLAMP / KI
        d = (err - self.prev_err) / dt if dt > 0 else 0.0
        self.prev_err = err
        return KFF * sp + KP * err + KI * self.i + KD * d

# ----------------------------------------------------------------------------
# MAIN
# ----------------------------------------------------------------------------
def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)

# globals for odometry + state
odo_l = 0   # total signed counts
odo_r = 0
mode = 'stop'   # 'stop' | 'duty' | 'vel' | 'twist'
duty_sp = [0.0, 0.0]   # open-loop duty setpoints (mode 'duty')
twist_v = 0.0   # twist-mode linear m/s
twist_w = 0.0   # twist-mode commanded angular rad/s (0 => hold heading)
hold_on = False # heading-hold engaged (driving straight)
hold_ref = 0.0  # heading (deg) to hold while straight
hold_i = 0.0    # heading-hold integral accumulator (deg*s), reset on (re)engage
last_cmd_ms = 0
imu = None      # MPU-6050 instance (set in main() if present)

def handle_line(line, pid_l, pid_r):
    """Parse one command line from the Orin.
    Commands:
      M <l> <r>      open-loop duty per wheel, each -1..1 (bench testing)
      V <l> <r>      closed-loop wheel velocity, m/s each
      T <v> <w>      twist: linear m/s, angular rad/s (diff-drive kinematics)
      S              stop (coast both)
      R              reset odometry counters
      P <kp> <ki> <kd>   set PID gains live (tuning)
      ?              print status
    """
    global mode, last_cmd_ms, odo_l, odo_r
    global KP, KI, KD
    global twist_v, twist_w, hold_on, hold_ref, hold_i
    last_cmd_ms = time.ticks_ms()
    p = line.split()
    if not p:
        return
    c = p[0]
    if c == 'M' and len(p) == 3:
        mode = 'duty'
        duty_sp[0] = clamp(float(p[1]), -1, 1)
        duty_sp[1] = clamp(float(p[2]), -1, 1)
    elif c == 'V' and len(p) == 3:
        mode = 'vel'
        pid_l.setpoint = clamp(float(p[1]), -MAX_WHEEL_MPS, MAX_WHEEL_MPS)
        pid_r.setpoint = clamp(float(p[2]), -MAX_WHEEL_MPS, MAX_WHEEL_MPS)
    elif c == 'T' and len(p) == 3:
        # twist: linear m/s + angular rad/s. Wheel setpoints are recomputed every control
        # tick (see main loop) so heading-hold can steer live. Engage hold when ~straight;
        # re-capture the reference heading when transitioning turn -> straight.
        mode = 'twist'
        twist_v = float(p[1]); twist_w = float(p[2])
        straight = (abs(twist_w) < W_EPS) and (abs(twist_v) > 1e-3)
        if straight:
            if not hold_on:
                hold_on = True
                hold_ref = imu.heading if (imu is not None and imu.ok) else 0.0
                hold_i = 0.0                # fresh integral each time we start holding
        else:
            hold_on = False
            hold_i = 0.0
    elif c == 'S':
        mode = 'stop'
        hold_on = False
        hold_i = 0.0
        pid_l.setpoint = 0.0; pid_r.setpoint = 0.0
        pid_l.reset(); pid_r.reset()
    elif c == 'R':
        odo_l = 0; odo_r = 0
    elif c == 'Z':
        if imu is not None:
            imu.zero()
    elif c == 'P' and len(p) == 4:
        KP = float(p[1]); KI = float(p[2]); KD = float(p[3])
    elif c == 'K' and len(p) == 2:        # relay -> Orin power: K 1 = Orin ON, K 0 = Orin CUT
        _orin(p[1] not in ('0', 'off', 'false'))
    elif c == '?':
        return 'status'
    return None


def _all_stop_pins():
    """Zero every motor PWM input so the wheels coast (no driver drive current)."""
    for gp in (2, 3, 14, 15):
        try:
            PWM(Pin(gp)).duty_u16(0)
        except Exception:
            pass


def _hibernate(imu, reason, sleep_ms):
    """Over-discharge protection: cut the controllable draw (motors coast, IMU asleep) and deep-sleep.
    machine.deepsleep wakes via reset -> main() re-runs its boot check, so we recover automatically once
    the pack is charged back above LOWPOWER_EXIT_V."""
    _all_stop_pins()
    try:
        if imu is not None and getattr(imu, "ok", False):
            imu.sleep()
    except Exception:
        pass
    try:
        print("# POWER: pack critically low (%s) -> hibernate %ds (charge to resume)" % (reason, sleep_ms // 1000))
    except Exception:
        pass
    time.sleep_ms(30)               # let the print flush over USB before the radio/USB powers down
    machine.deepsleep(sleep_ms)     # wakes by reset -> boot check re-runs


def _powersave_hold(wifi, pack, imu):
    """RELAY_AUTOCUT path: CUT the Orin (de-energize, for energize-to-power wiring) and HOLD, auto-restoring
    once the pack is charging. WiFi is off on this board, so recovery is charge-based (or the 30-min hibernate
    fallback, which on wake reboots and re-checks)."""
    try:
        from robot_control.flatbot_control.firmware.power import LOWPOWER_EXIT_V
    except Exception:
        LOWPOWER_EXIT_V = 10.8
    _all_stop_pins()
    _orin(False)                          # de-energize -> Orin OFF
    try:
        print("# POWER: low battery -> Orin CUT; auto-restore on charge", flush=True)
    except Exception:
        pass
    t0 = time.ticks_ms()
    while True:
        if wifi is not None:
            wifi.poll()
        if _orin_is_on():                 # externally powered back on (e.g. WiFi /wake) -> resume
            print("# POWER: restored -> restart", flush=True); time.sleep_ms(80); machine.reset()
        try:
            pack.update(0.2)
            if pack.ina.ok and pack._v_rest >= LOWPOWER_EXIT_V:      # charging -> restore power
                _orin(True); print("# POWER: charged -> Orin restored", flush=True)
                time.sleep_ms(80); machine.reset()
        except Exception:
            pass
        if time.ticks_diff(time.ticks_ms(), t0) > 1800000:          # 30 min, no charge -> last-resort sleep
            _hibernate(imu, "powersave-hold timeout", 60000)         # Hi-Z -> de-energized -> Orin stays cut
        time.sleep_ms(150)


def main():
    global odo_l, odo_r, mode, last_cmd_ms, hold_on, hold_i

    global relay                          # FIRST thing at boot: hold the relay in the Orin-POWERED state so
    relay = Pin(RELAY_PIN, Pin.OUT)       # the Orin comes up ASAP (energize-to-power wiring; Pico is upstream)
    _orin(True)

    uart = UART(0, baudrate=115200, tx=Pin(0), rx=Pin(1))
    setup_encoders()
    ml = Motor(2, 3, invert=LEFT_MOTOR_INVERT)
    mr = Motor(14, 15, invert=RIGHT_MOTOR_INVERT)
    pid_l = PID(); pid_r = PID()

    # This clone board has an ESP8285 on UART0 (GP0/GP1) whose WiFi current BROWNS OUT the board (reboot
    # loop). Unless we deliberately use WiFi, quiet the ESP at the very start of boot — quit WiFi + never
    # auto-reconnect — so it can't destabilize the motor controller. Use machine.UART (drivetrain.UART is
    # hijacked to the USB console by main.py).
    if not WIFI_ENABLED:
        try:
            _esp = machine.UART(0, baudrate=115200, tx=Pin(0), rx=Pin(1), timeout=150)
            for _c in (b"AT+CWQAP", b"AT+CWAUTOCONN=0", b"AT+CWMODE=0"):
                _esp.write(_c + b"\r\n"); time.sleep_ms(250); _esp.read()
            _esp.deinit()
        except Exception:
            pass

    global imu
    # One shared I2C0 bus (GP8/GP9) for both the INA226 pack monitor and the MPU-6050.
    i2c0 = I2C(0, sda=Pin(8), scl=Pin(9), freq=400_000)
    try:
        from robot_control.flatbot_control.firmware.power import PackMonitor
        pack = PackMonitor(i2c0)
    except Exception:
        pack = None
    try:
        from robot_control.flatbot_control.firmware.imu import IMU
        imu = IMU(i2c0)                       # calibrates gyro bias (robot must be still ~0.6s)
        if not imu.ok:
            imu = None
    except Exception:
        imu = None

    try:
        from robot_control.flatbot_control.firmware.power import LOWPOWER_ENTER_V, LOWPOWER_EXIT_V, LOWPOWER_SLEEP_MS, LOWPOWER_BOOT_WIN_MS
    except Exception:
        LOWPOWER_ENTER_V, LOWPOWER_EXIT_V, LOWPOWER_SLEEP_MS, LOWPOWER_BOOT_WIN_MS = 9.6, 10.8, 60000, 3000

    # --- WiFi power-manager (Pico W): remote wake/sleep + IP registration; polled in the loop ---
    # GATED: only start WiFi if this board's CYW43 radio actually initializes. On a non-W board / a CYW43
    # fault, network.WLAN().active(True) fails ("Failed to start CYW43") — probe it in isolation FIRST so a
    # broken radio can never take down the motor loop. WIFI_ENABLED=False disables the whole path.
    global wifi
    wifi = None
    def _relay_is_off():
        return relay is not None and relay.value() == (1 if RELAY_ACTIVE_LOW else 0)
    def _pstatus():
        return {"ok": True, "relay": ("off" if _relay_is_off() else "on"),
                "v": round(pack.v, 2) if pack else None,
                "soc": int(pack.soc * 100 + 0.5) if pack else None,
                "ip": (wifi.ip if wifi else None)}
    if WIFI_ENABLED:
        _radio_ok = False
        try:
            import network
            _w = network.WLAN(network.STA_IF); _w.active(True); _radio_ok = True   # raises if no CYW43
        except Exception as e:
            print('# WiFi radio unavailable (%r) -> WiFi disabled' % e, flush=True)
        if _radio_ok:
            try:
                from robot_control.flatbot_control.firmware.wifi_mgr import WifiMgr
                wifi = WifiMgr(on_wake=lambda: _set_relay(False), on_sleep=lambda: _set_relay(True), status_fn=_pstatus)
            except Exception as e:
                print('# wifi_mgr init failed: %r' % e, flush=True); wifi = None

    # --- over-discharge guard: the Pico runs off the PACK, so it keeps draining when the Orin is off.
    #     Stay responsive briefly (so mpremote can break in to reflash), then act if the pack is low. ---
    if pack is not None and pack.ina.ok:
        _t = time.ticks_add(time.ticks_ms(), LOWPOWER_BOOT_WIN_MS)
        while time.ticks_diff(_t, time.ticks_ms()) > 0:
            time.sleep_ms(50)
        try:
            _v = pack.ina.bus_v()
        except Exception:
            _v = 99.0
        if _v <= LOWPOWER_ENTER_V:
            if RELAY_AUTOCUT and relay is not None:
                _powersave_hold(wifi, pack, imu)
            else:
                _hibernate(imu, 'boot v=%.2f' % _v, LOWPOWER_SLEEP_MS)

    dt_ctrl = 1.0 / CONTROL_HZ
    ctrl_us = int(1_000_000 / CONTROL_HZ)
    telem_every = max(1, CONTROL_HZ // TELEM_HZ)
    tick = 0
    stall_l = 0; stall_r = 0
    low_ticks = 0
    last_cmd_ms = time.ticks_ms()
    buf = b''

    uart.write(b'# pico drivetrain fw ready\n')

    next_us = time.ticks_us()
    while True:
        # ---- serial: read available bytes, dispatch complete lines ----
        n = uart.any()
        if n:
            buf += uart.read(n)
            while b'\n' in buf:
                idx = buf.index(b'\n')
                raw = buf[:idx]
                buf = buf[idx+1:]
                try:
                    line = raw.decode().strip()
                except Exception:
                    line = ''
                if line:
                    try:
                        r = handle_line(line, pid_l, pid_r)
                        if r == 'status':
                            uart.write('# mode={} spL={:.3f} spR={:.3f} odoL={} odoR={}\n'.format(
                                mode, pid_l.setpoint, pid_r.setpoint, odo_l, odo_r))
                    except Exception as e:
                        uart.write('# err: {}\n'.format(e))

        # ---- fixed-rate control tick ----
        now = time.ticks_us()
        if time.ticks_diff(now, next_us) < 0:
            continue
        next_us = time.ticks_add(next_us, ctrl_us)

        dl, dr = fold_counts()
        odo_l += dl; odo_r += dr
        vl = dl * M_PER_COUNT * CONTROL_HZ   # m/s (dl counts in one 1/CONTROL_HZ tick)
        vr = dr * M_PER_COUNT * CONTROL_HZ

        if pack is not None:
            pack.update(dt_ctrl)             # coulomb-count SOC each tick (non-fatal)
            # UV safety: at the loaded cutoff, force motors off (protects the pack under load).
            if pack.undervoltage_cut():
                mode = 'stop'; hold_on = False; hold_i = 0.0
                pid_l.setpoint = 0.0; pid_r.setpoint = 0.0
                duty_sp[0] = 0.0; duty_sp[1] = 0.0
            # over-discharge guard: if the RESTED voltage stays critically low (~Orin off, pack draining),
            # hibernate to cut the Pico's own draw. Rested (not loaded) V so motor sag never trips it.
            if pack.ina.ok and pack._seeded and pack._v_rest <= LOWPOWER_ENTER_V:
                low_ticks += 1
                if low_ticks >= int(CONTROL_HZ * 5):     # sustained ~5s
                    if RELAY_AUTOCUT and relay is not None:
                        _powersave_hold(wifi, pack, imu)     # cut Orin, hold on WiFi, auto-wake on charge
                    else:
                        _hibernate(imu, 'run v_rest=%.2f' % pack._v_rest, LOWPOWER_SLEEP_MS)
            else:
                low_ticks = 0
        if imu is not None:
            imu.update(dt_ctrl)              # integrate yaw heading each tick (non-fatal)
        if wifi is not None and (tick % 3 == 0):
            wifi.poll()                      # service WiFi wake/status (non-blocking) a few times/sec

        # safety watchdog
        if time.ticks_diff(time.ticks_ms(), last_cmd_ms) > CMD_TIMEOUT_MS:
            mode = 'stop'
            hold_on = False
            hold_i = 0.0
            pid_l.setpoint = 0.0; pid_r.setpoint = 0.0

        # twist mode: recompute wheel setpoints every tick so heading-hold steers live.
        if mode == 'twist':
            if hold_on and imu is not None and imu.ok:
                herr = imu.heading - hold_ref
                if herr > 180.0:
                    herr -= 360.0
                elif herr < -180.0:
                    herr += 360.0
                hold_i += herr * dt_ctrl                    # accumulate (deg*s)
                if hold_i > HOLD_I_CLAMP:                   # anti-windup
                    hold_i = HOLD_I_CLAMP
                elif hold_i < -HOLD_I_CLAMP:
                    hold_i = -HOLD_I_CLAMP
                w_cmd = HOLD_SIGN * (HOLD_KP * herr + HOLD_KI * hold_i + HOLD_KD * imu.rate)
                if w_cmd > HOLD_W_MAX:
                    w_cmd = HOLD_W_MAX
                elif w_cmd < -HOLD_W_MAX:
                    w_cmd = -HOLD_W_MAX
            else:
                w_cmd = twist_w
            sl = twist_v - w_cmd * TRACK_WIDTH_M * 0.5
            sr = twist_v + w_cmd * TRACK_WIDTH_M * 0.5
            pid_l.setpoint = clamp(sl, -MAX_WHEEL_MPS, MAX_WHEEL_MPS)
            pid_r.setpoint = clamp(sr, -MAX_WHEEL_MPS, MAX_WHEEL_MPS)

        # stall-aware re-kick: a wheel commanded to move but showing no encoder
        # motion has stalled below its sustain duty -> arm another stiction kick.
        cmd_l = duty_sp[0] if mode == 'duty' else (pid_l.setpoint if mode in ('vel', 'twist') else 0.0)
        cmd_r = duty_sp[1] if mode == 'duty' else (pid_r.setpoint if mode in ('vel', 'twist') else 0.0)
        if cmd_l != 0.0 and dl == 0:
            stall_l += 1
            if stall_l >= STALL_TICKS:
                ml._stopped = True; stall_l = 0     # forces re-kick on this tick's drive()
        else:
            stall_l = 0
        if cmd_r != 0.0 and dr == 0:
            stall_r += 1
            if stall_r >= STALL_TICKS:
                mr._stopped = True; stall_r = 0
        else:
            stall_r = 0

        if mode == 'duty':
            ml.drive(duty_sp[0]); mr.drive(duty_sp[1])
        elif mode == 'vel' or mode == 'twist':
            ul = clamp(pid_l.update(vl, dt_ctrl), -1, 1)
            ur = clamp(pid_r.update(vr, dt_ctrl), -1, 1)
            ml.drive(ul); mr.drive(ur)
        else:  # stop
            ml.coast(); mr.coast()

        # ---- telemetry ----
        tick += 1
        if tick >= telem_every:
            tick = 0
            # O <t_ms> <odoL_counts> <odoR_counts> <vL_mps> <vR_mps>
            t_ms = time.ticks_ms()
            uart.write('O {} {} {} {:.4f} {:.4f}\n'.format(
                t_ms, odo_l, odo_r, vl, vr))
            # B <t_ms> <mV> <mA> <mW> <soc%> <flags>  (pack telemetry, if INA226 present)
            if pack is not None and pack.ina.ok:
                uart.write(pack.telem_line(t_ms) + '\n')
            # I <t_ms> <heading_deg> <rate_dps>  (yaw, if MPU-6050 present)
            if imu is not None and imu.ok:
                uart.write(imu.telem_line(t_ms) + '\n')

if __name__ == '__main__':
    main()
