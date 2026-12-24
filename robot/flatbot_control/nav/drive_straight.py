#!/usr/bin/env python3
"""drive_straight.py — deploy the RL DRIVE-STRAIGHT primitive (rl/straight_sac.zip) on a real JetBot.

Drives the bot straight FORWARD or BACKWARD by a target distance, holding heading with the learned
policy (robust to motor asymmetry / battery). Feeds the policy exactly the StraightEnv observation from
run-time signals:
  * heading error + rate  <- agent /imu  (IMU zeroed at the start = the straight line)
  * battery %             <- agent /status telemetry
  * distance moved        <- OVERHEAD PTZ tracking the bot (self-scaled from the bot's known width);
                             falls back to odometry (speed x time) if the overhead detector isn't seeing it
  * last [left,right]      <- previous action

  python3 nav/drive_straight.py <bot> <dist_m>        # +ve = forward, -ve = backward  (e.g. 0.5  or  -0.3)
      [--odom]        # force odometry distance (skip the overhead camera)
      [--speed-mps S] # odometry: metres/sec at full duty (default 0.5, from the reverse-log calibration)
      [--timeout T]

Runs on the server host (has stable_baselines3 + OpenCV); talks to the bot over the fleet HTTP API.
"""
import os, sys, json, time, math, argparse, urllib.request
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)                                          # nav/ (slip_safe, robot_db)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "rl"))
from straight_env import norm_turn, V_REF        # shared obs normalisation (keep sim & deploy in lockstep)
import slip_safe                                 # REUSABLE slip-safe layer (governor + hot-reload policy + profile)
import robot_db                                  # per-bot DB (motor profile + measured duty->speed curve)
SERVER = os.environ.get("NANOBOT_SERVER", "http://127.0.0.1:8080")
POLICY = os.path.join(os.path.dirname(HERE), "rl", "straight_sac.zip")
D_MAX = 1.2                      # must match rl/straight_env.py
STEER_SCALE = 0.30               # must match rl/straight_env.py (action = [throttle, steer])
LOGDIR = os.path.join(os.path.dirname(HERE), "logs", "straight")   # per-run transition logs for online learning
# ONLINE learning (opt-in): stddev of exploration noise added to the action so real runs gather diverse
# (s,a,s') for rl/online_straight.py. 0 = OFF (deterministic, safe default). e.g. STRAIGHT_EXPLORE=0.1
STRAIGHT_EXPLORE = float(os.environ.get("STRAIGHT_EXPLORE", "0"))
ROBOT_WIDTH_M = 0.13             # JetBot body width — self-scales the overhead pixels->metres
DT = 0.1                         # control tick (matches the env)
CAM_HOST, CAM_USER, CAM_PASS = "192.168.16.62", "admin", os.environ.get("PTZ_PASS", "AIClub_2026")
PTZ_HOME = (530, 267, 19)


def _get(path, timeout=5):
    with urllib.request.urlopen("%s%s" % (SERVER, path), timeout=timeout) as r:
        return json.load(r)


def _post(path, body, timeout=5):
    req = urllib.request.Request("%s%s" % (SERVER, path), data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"}, method="POST")
    try:
        urllib.request.urlopen(req, timeout=timeout).read()
    except Exception:
        pass


def drive(bot, l, r):
    _post("/api/robots/%s/drive" % bot, {"left": float(l), "right": float(r)}, timeout=4)


def stop(bot):
    _post("/api/robots/%s/stop" % bot, {}, timeout=4)


def imu(bot):
    try:
        return _get("/api/robots/%s/imu" % bot, timeout=1.5)   # short: a blip must not stall the control loop
    except Exception:
        return {}


def imu_zero(bot):
    _post("/api/robots/%s/imu/zero" % bot, {}, timeout=4)


def battery_frac(bot):
    try:
        for rr in _get("/api/robots")["robots"]:
            if rr["id"] == bot:
                p = (rr.get("battery") or {}).get("percent")
                return max(0.0, min(1.0, (p if p is not None else 70) / 100.0))
    except Exception:
        pass
    return 0.7


# ---- overhead distance tracking (no wheel encoders -> use the overhead cam) --------------------
def overhead_all():
    """Return [(cx, cy, width_px, conf), ...] for every 'robot' box in the overhead detector."""
    out = []
    try:
        d = _get("/api/detect/status", timeout=4)
        for b in (d.get("result") or {}).get("boxes", []):    # [cls, conf, x1,y1,x2,y2, name, ...]
            if len(b) >= 7 and str(b[6]) in ("robot", "dog_robot", "tonypi"):
                x1, y1, x2, y2 = b[2], b[3], b[4], b[5]
                out.append((0.5 * (x1 + x2), 0.5 * (y1 + y2), abs(x2 - x1), b[1]))
    except Exception:
        pass
    return out


def overhead_bot(near=None):
    """Return (cx, cy, width_px) of the tracked robot, or None. With `near`=(x,y) pick the box CLOSEST
    to it (robust when several robots share the frame — follows the same bot, not the highest-conf one);
    without it, pick the highest-conf box (used to acquire the target at the start)."""
    boxes = overhead_all()
    if not boxes:
        return None
    if near is not None:
        b = min(boxes, key=lambda c: (c[0] - near[0]) ** 2 + (c[1] - near[1]) ** 2)
    else:
        b = max(boxes, key=lambda c: c[3])                    # highest conf
    return (b[0], b[1], b[2])


# ---- odometry speed model: measured duty->rev/s curve (nav/calibrate_speed.py), else linear guess ----
def load_speed_model(bot, fallback_mps):
    """Return (speed_fn(duty)->m/s, label). Uses the bot's overhead-measured duty->speed curve if present
    (distance = revs x circumference), else the flat linear `fallback_mps` at full duty."""
    curve = None
    try:
        curve = robot_db.get_speed_curve(bot)
    except Exception:
        curve = None
    pts = (curve or {}).get("points") or []
    if len(pts) >= 2:
        circ = math.pi * float(curve.get("wheel_diam_m", 0.065))
        xs = [p["duty"] for p in pts]
        rps = [p["revps"] for p in pts]

        def speed(duty):                                   # piecewise-linear in rev/s, then x circumference
            d = abs(duty)
            if d <= xs[0]:                                 # below first measured duty: linear from origin
                return (rps[0] * d / xs[0]) * circ if xs[0] > 0 else 0.0
            if d >= xs[-1]:                                # above last: hold (extrapolation is unsafe)
                return rps[-1] * circ
            for i in range(1, len(xs)):
                if d <= xs[i]:
                    f = (d - xs[i - 1]) / (xs[i] - xs[i - 1])
                    return (rps[i - 1] + f * (rps[i] - rps[i - 1])) * circ
            return rps[-1] * circ

        return speed, "rev-curve(%dpts, wheel %.1fcm)" % (len(pts), 200 * (circ / math.pi))
    return (lambda duty: abs(duty) * fallback_mps), "linear(%.2f m/s @ full duty)" % fallback_mps


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bot")
    ap.add_argument("dist", type=float, help="signed target distance in metres (+forward / -backward)")
    ap.add_argument("--odom", action="store_true", help="force odometry distance (skip overhead cam)")
    ap.add_argument("--speed-mps", type=float, default=0.5, help="odometry m/s at full duty")
    ap.add_argument("--max-duty", type=float, default=None,
                    help="safety cap on final L/R (default = the bot's calibrated slip_limit)")
    ap.add_argument("--surface", type=float, default=1.0, help="traction hint 0..1 (1=grippy floor)")
    ap.add_argument("--adapt", dest="adapt", action="store_true", default=True,
                    help="LIVE slip-adaptation: back off duty on slip, probe up when clean, and update the "
                         "bot's profile from the run (default ON)")
    ap.add_argument("--no-adapt", dest="adapt", action="store_false")
    ap.add_argument("--timeout", type=float, default=25.0)
    a = ap.parse_args()

    if not os.path.exists(POLICY):
        sys.exit("no policy at %s — train it first (rl/train_straight.py)" % POLICY)
    policy = slip_safe.Policy(POLICY)                # HOT-RELOADING loader: auto-syncs to online retrains
    try:                                             # WARM UP torch now: the first predict JITs for ~7 s,
        policy.predict(np.zeros(15, np.float32), deterministic=True)   # which would otherwise stall tick 1
    except Exception:
        pass

    prof = slip_safe.load_motor_profile(a.bot)       # DB-backed per-bot profile
    max_duty = a.max_duty if a.max_duty is not None else float(prof.get("recommended_max_duty", 1.0))
    direction = 1.0 if a.dist >= 0 else -1.0
    target = abs(a.dist)
    print("[straight] %s -> %s %.2fm  (policy=%s)"
          % (a.bot, "FORWARD" if direction > 0 else "BACKWARD", target, os.path.basename(POLICY)), flush=True)
    print("[straight] motor profile: turn_est=%.1f slip_limit=%.2f fwd_rev=%.2f -> max_duty=%.2f surface=%.2f"
          % (prof["turn_est"], prof["slip_limit"], prof["fwd_rev_balance"], max_duty, a.surface), flush=True)

    st0 = imu(a.bot)
    if not st0.get("present"):
        print("[straight] WARNING: %s reports no IMU — heading-hold will be poor" % a.bot, flush=True)
    imu_zero(a.bot); time.sleep(0.3)                      # zero heading = the straight line

    # distance source: overhead cam (self-scaled) unless --odom or the bot isn't detected
    use_overhead = not a.odom
    ref = overhead_bot() if use_overhead else None
    scale = None
    speed_fn, speed_lbl = load_speed_model(a.bot, a.speed_mps)   # odometry fallback model (rev-curve or linear)
    gscale = None                                         # metres/pixel from the 2 ground markers (preferred)
    try:
        import ground_scale
        gs = ground_scale.load_scale()
        if gs and gs.get("m_per_px"):
            gscale = float(gs["m_per_px"])
    except Exception:
        gscale = None
    if ref:
        if gscale:
            scale = gscale                                # exact: known-baseline ground markers
            print("[straight] distance via OVERHEAD cam (scale=%.5f m/px, ground-markers)" % scale, flush=True)
        else:
            scale = ROBOT_WIDTH_M / max(ref[2], 1.0)      # fallback: self-scale from the bot's body width
            print("[straight] distance via OVERHEAD cam (scale=%.5f m/px, body-width)" % scale, flush=True)
    else:
        use_overhead = False
        print("[straight] distance via ODOMETRY (overhead bot not detected)" if not a.odom
              else "[straight] distance via ODOMETRY (--odom)", flush=True)
        print("[straight] odom speed model: %s" % speed_lbl, flush=True)

    last = np.zeros(2, np.float32)
    moved = 0.0; prev_moved = 0.0
    track_xy = (ref[0], ref[1]) if ref else None          # last overhead position (nearest-box tracking)
    yaw_gain_n = norm_turn(float(prof["turn_est"]))
    slip_limit = float(prof["slip_limit"]); fwd_rev = float(prof["fwd_rev_balance"]); surface = float(a.surface)
    # LIVE slip governor (shared slip_safe layer): bounded duty cap that reacts to slip within the run.
    gov = slip_safe.SlipGovernor({**prof, "recommended_max_duty": max_duty}, adapt=a.adapt)
    os.makedirs(LOGDIR, exist_ok=True)
    logf = open(os.path.join(LOGDIR, time.strftime("%Y%m%d-%H%M%S") + ".jsonl"), "w")
    logf.write(json.dumps({"_meta": {"bot": a.bot, "target": target, "dir": direction,
                                     "explore": STRAIGHT_EXPLORE, "src": "overhead" if ref else "odom"}}) + "\n")
    step = 0
    t0 = time.monotonic()
    last_st = {}                                                     # last GOOD imu reading (reuse on a blip)
    batt = battery_frac(a.bot); batt_t = time.monotonic()           # cache: battery changes slowly, poll rarely
    while time.monotonic() - t0 < a.timeout:
        tick_start = time.monotonic()
        st = imu(a.bot)
        if st:
            last_st = st                                             # keep the good reading
        else:
            st = last_st                                             # blip: reuse last, never feed the policy zeros
        h = math.radians(float(st.get("heading_deg", 0.0)))          # deviation from the straight line
        omega = math.radians(float(st.get("rate_dps", 0.0)))
        if time.monotonic() - batt_t > 3.0:                          # refresh battery ~every 3 s (was every tick)
            batt = battery_frac(a.bot); batt_t = time.monotonic()

        # measured distance moved (in the travel direction)
        if use_overhead:
            cur = overhead_bot(near=track_xy)             # follow the SAME bot among several in frame
            if cur:
                track_xy = (cur[0], cur[1])
                moved = math.hypot(cur[0] - ref[0], cur[1] - ref[1]) * scale
        # else moved is accumulated below from odometry

        remaining = target - moved
        # slip feedback: how fast we ACTUALLY moved this tick vs how hard we commanded last tick.
        achieved = ((moved - prev_moved) / DT) / V_REF               # normalised measured translation
        achieved = float(np.clip(achieved, -1.5, 1.5)); prev_moved = moved
        cmd_mag = 0.5 * (abs(last[0]) + abs(last[1]))                 # last commanded throttle magnitude
        slip_signal = float(np.clip(cmd_mag - max(achieved, 0.0), 0.0, 1.0))   # commanded a lot, moved little
        obs = np.array([math.sin(h), math.cos(h), h / math.pi, omega, direction,
                        float(np.clip(remaining / D_MAX, -1.5, 1.5)), batt,
                        last[0], last[1],
                        yaw_gain_n, slip_limit, fwd_rev,
                        achieved, slip_signal, surface], np.float32)
        act, _ = policy.predict(obs, deterministic=True)          # hot-reloading policy (auto-syncs on retrain)
        if STRAIGHT_EXPLORE > 0.0:                                    # opt-in exploration (data gathering)
            act = np.asarray(act, np.float32) + np.random.normal(0.0, STRAIGHT_EXPLORE, size=np.shape(act))
        throttle, steer = float(act[0]), float(act[1])            # action = [throttle, steer]

        # ---- LIVE slip governor (shared slip_safe layer): react to slip, cap the wheels ----
        cap = gov.observe(slip_signal, float(st.get("rate_dps", 0.0)))
        l = float(np.clip(throttle + STEER_SCALE * steer, -1, 1))
        r = float(np.clip(throttle - STEER_SCALE * steer, -1, 1))
        l, r = gov.cap(l, r)
        last = np.array([l, r], np.float32)

        if not use_overhead:                                          # odometry: integrate measured wheel speed
            moved += speed_fn(0.5 * (l + r)) * DT                     # rev/s x circumference (or linear fallback)

        # SUCCESS requires reaching the target distance AND still being straight (matches the sim's
        # herr<8deg arrival gate; 12deg here allows for IMU noise). Distance-only "arrived" masked
        # spin-outs — runs logged success at 130/275deg heading (rl/sysid_straight.py audit).
        HERR_TOL_DEG = 12.0
        dist_done = remaining <= 0.02
        arrived = dist_done and abs(math.degrees(h)) <= HERR_TOL_DEG
        logf.write(json.dumps({"step": step, "state": [round(float(v), 4) for v in obs],
                               "act": [round(l, 4), round(r, 4)], "moved": round(moved, 3),
                               "remaining": round(target - moved, 3), "herr_deg": round(math.degrees(h), 1),
                               "cap": round(cap, 3), "arrived": bool(arrived)}) + "\n"); logf.flush(); step += 1
        print("[straight] moved=%.2f/%.2f herr=%+.1f rate=%+.1f batt=%.2f slip=%.2f cap=%.2f -> L=%+.2f R=%+.2f"
              % (moved, target, math.degrees(h), st.get("rate_dps", 0.0), batt, slip_signal, cap, l, r), flush=True)

        if dist_done:                                # reached target distance -> STOP (don't overshoot)
            stop(a.bot); logf.close()
            if a.adapt:
                o, n = slip_safe.persist_adaptation(a.bot, prof, gov)
                if o is not None:
                    print("[straight] profile updated: max_duty %.2f -> %.2f (slip_events=%d)"
                          % (o, n, gov.slip_events), flush=True)
            el = time.monotonic() - t0
            if arrived:
                print("[straight] ARRIVED (moved %.2fm, heading err %+.1f°) ✅  [%d ticks in %.1fs = %.1f Hz]"
                      % (moved, math.degrees(h), step, el, step / max(el, 1e-3)), flush=True)
                return 0
            print("[straight] reached distance but VEERED (moved %.2fm, heading err %+.1f° > %g°) ❌  "
                  "[%d ticks in %.1fs]" % (moved, math.degrees(h), HERR_TOL_DEG, step, el), flush=True)
            return 2                                  # distinct code: distance reached but off-heading
        drive(a.bot, l, r)
        time.sleep(max(0.0, DT - (time.monotonic() - tick_start)))    # pace to 10 Hz; if work>DT, don't add delay
    logf.close()

    stop(a.bot)
    if a.adapt:
        slip_safe.persist_adaptation(a.bot, prof, gov)
    print("[straight] timeout — moved %.2f/%.2fm" % (moved, target), flush=True)
    return 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        stop(sys.argv[1] if len(sys.argv) > 1 else ""); print("\n[straight] interrupted -> stopped")
