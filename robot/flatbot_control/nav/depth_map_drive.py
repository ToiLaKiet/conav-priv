#!/usr/bin/env python3
"""Build the room DRIVABLE BOUNDARY from flatbot's onboard OAK-D DEPTH (not just driven positions).

Why depth: the old boundary was the convex hull of where the wheels went, so it could only ever be
as good as the driving and never saw the walls/desks the robot didn't bump into. flatbot has a
forward OAK-D, so it can SEE the free floor and where it ends. We fuse that into the overhead frame:

  at each scan the robot is STATIONARY; we MEASURE its heading with a tiny nudge (flatbot's overhead
  heading is otherwise unreliable), grab a depth frame, turn it into a robot-local free-range fan
  (nav/depth_boundary.local_topdown), and STAMP that fan into a 960x540 overhead free-space
  accumulator at the robot's overhead position + measured heading. Four ~90-deg-apart scans per spot
  give 360 coverage with NO yaw integration and NO translation smear. The drivable region is the
  accumulated free space (minus seen obstacles); we erode it for a margin and save nav/boundary.json.

    python3 nav/depth_map_drive.py [bot13] [--spots 3] [--scans 4] [--margin 34]
"""
import os, sys, time, json, argparse, urllib.request, threading
import numpy as np
import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import navigate as N
import robot_control.flatbot_control.nav.depth_boundary as DB

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "boundary.json")            # the LIVE geofence (enforced) — promote to it only when sane
STAGE = os.path.join(HERE, "boundary_depth.json")    # depth run writes here every scan (safe to be partial)
DBG = os.path.join(HERE, "boundary_depth_debug.jpg")
MAP_PNG = os.path.join(HERE, "walkable_map.png")     # the 2D WALKABLE-ZONE map (the deliverable)
PROMOTE_MIN, PROMOTE_MAX = 0.03, 0.6                 # only replace the live boundary if area is in this band
W, H = N.W, N.H
PPM = N.RL_PIX_PER_M                              # true overhead px per metre (~201.6) for real->overhead
BEAR_SIGN = float(os.environ.get("DEPTH_BEAR_SIGN", "1"))   # flip if the fan lands mirror-imaged
MIN_VOTES = 1                                     # a cell is free if >= this many scans saw it free
FREE_CAP_M = 4.0                                  # don't stamp free beyond this (far depth is noisy)


# ------------------------- depth client (via the fleet proxy) -------------------------
def _meta(bot):
    d = json.loads(urllib.request.urlopen(N.BASE + "/api/robots/%s/depth_meta" % bot, timeout=20).read())
    return d["meta"]


_KEEPALIVE = {"run": False}


def _keepalive_loop(bot):
    """Ping the OAK depth pipeline every 5s so it builds ONCE per session (no cold-rebuild churn,
    which was wedging the USB device when scans were spaced >12s apart)."""
    while _KEEPALIVE["run"]:
        try:
            urllib.request.urlopen(N.BASE + "/api/robots/%s/depth_keepalive" % bot, timeout=10).read()
        except Exception:
            pass
        time.sleep(5.0)


def start_keepalive(bot):
    _KEEPALIVE["run"] = True
    threading.Thread(target=_keepalive_loop, args=(bot,), daemon=True).start()


def stop_keepalive():
    _KEEPALIVE["run"] = False


def _grab_raw(bot, tries=2):
    """Fetch raw depth PNG(s) (mm) -> uint16, median-fused across `tries` to fill stereo gaps.
    Assumes the pipeline is kept warm by the keepalive, so each grab is a fast single request."""
    frames = []
    for _ in range(tries):
        try:
            buf = urllib.request.urlopen(N.BASE + "/api/robots/%s/depth_raw" % bot, timeout=35).read()
            a = cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_UNCHANGED)
            if a is not None and a.dtype == np.uint16:
                frames.append(a.astype(np.float32))
        except Exception as e:
            print("  depth grab err: %s" % e, flush=True)
        time.sleep(0.2)
    if not frames:
        return None
    stack = np.stack(frames, 0)
    stack[stack == 0] = np.nan                    # ignore invalids in the median
    with np.errstate(all="ignore"):
        med = np.nanmedian(stack, 0)
    med[np.isnan(med)] = 0
    return med.astype(np.uint16)


# ------------------------- pose (position + MEASURED heading) -------------------------
def pose(bot):
    """Nudge forward, then read the moved blob -> (cx, cy, heading_unit). Heading = pure displacement
    direction (reliable even though flatbot's pose-model heading is noisy). flatbot is weak / low on
    charge, so ESCALATE the nudge over a few attempts until it moves a detectable amount."""
    cf = N._cls_of(bot)
    _, b0 = N.detect(cf)
    if not b0:
        return None
    for duty, mult in ((0.45, 1.6), (0.6, 2.2), (0.75, 2.8)):     # try harder if it barely moved
        N.drive_bot(bot, duty, duty); time.sleep(N._burst(bot) * mult); N.stop_bot(bot); time.sleep(0.9)
        N.detect(cf)                                  # flush the stale in-motion frame
        _, b1 = N.detect(cf)
        best, bestd = None, -1
        for nb in b1:
            d = min((np.hypot(nb["cx"] - o["cx"], nb["cy"] - o["cy"]) for o in b0), default=0)
            if bestd < d <= 110:
                bestd, best = d, nb
        if best is not None and bestd >= 6:
            prev = min(b0, key=lambda o: np.hypot(o["cx"] - best["cx"], o["cy"] - best["cy"]))
            hx, hy = best["cx"] - prev["cx"], best["cy"] - prev["cy"]
            n = np.hypot(hx, hy) or 1.0
            return best["cx"], best["cy"], hx / n, hy / n
        b0 = b1 or b0                                 # carry forward the latest sighting for the next try
    return None


# ------------------------- overhead fusion -------------------------
# Accumulators persist to disk so coverage BUILDS UP across runs — flatbot is too weak to do a full
# 360 scan in one go, so each short run (1-2 scans) adds to the same map until the boundary is good.
ACC_FREE = os.path.join(HERE, "boundary_free.npy")
ACC_OCC = os.path.join(HERE, "boundary_occ.npy")
FREE = np.zeros((H, W), np.float32)
OCC = np.zeros((H, W), np.float32)


def load_acc():
    global FREE, OCC
    try:
        f, o = np.load(ACC_FREE), np.load(ACC_OCC)
        if f.shape == (H, W) and o.shape == (H, W):
            FREE, OCC = f, o
            print("depth-map: loaded prior coverage (max %d scans/cell) — accumulating" % int(FREE.max()), flush=True)
    except Exception:
        pass


def save_acc():
    try:
        np.save(ACC_FREE, FREE); np.save(ACC_OCC, OCC)
    except Exception as e:
        print("  acc save err: %s" % e, flush=True)


CALIB_FILE = os.path.join(HERE, "birdeye_calib.json")
_BE = {}


def _birdeye():
    """Ground-plane homography (overhead image px -> top-down metric canvas), from birdeye_calib.json.
    Same calibration the live 3D twin uses (nav/birdeye.py). Cached. Returns dict or None."""
    if _BE:
        return _BE
    try:
        cal = json.load(open(CALIB_FILE))
        img_pts = np.float32(cal["image_pts"]); world = np.float32(cal["world_pts"])
        ppm = cal.get("ppm", 70); mg = cal.get("margin_m", 0.8)
        wmin = world.min(0); wmax = world.max(0)
        ow = int((wmax[0] - wmin[0] + 2 * mg) * ppm); oh = int((wmax[1] - wmin[1] + 2 * mg) * ppm)
        out_pts = np.float32([[(p[0] - wmin[0] + mg) * ppm, oh - (p[1] - wmin[1] + mg) * ppm] for p in world])
        _BE.update(H=cv2.getPerspectiveTransform(img_pts, out_pts), ow=ow, oh=oh, ppm=ppm, mg=mg,
                   wmin=wmin, wmax=wmax)
        return _BE
    except Exception as e:
        print("  birdeye calib load err: %s" % e, flush=True)
        return None


def render_map(positions=None):
    """Render the BIRD'S-EYE 2D WALKABLE-ZONE MAP with a POLYGON border, from the accumulators.
    Warps the overhead-frame occupancy (floor plane) to a true top-down metric canvas via the ground
    homography, cleans the walkable region, and outlines it as a polygon:
        green = WALKABLE   red = OBSTACLE   grey = UNKNOWN   yellow outline = walkable-zone border.
    Saves nav/walkable_map.png; returns the walkable-border polygon in METRES (or [] if none yet)."""
    walk_oh = (FREE >= 1)
    obst_oh = cv2.dilate((OCC >= 2).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
    walk_oh = walk_oh & ~obst_oh
    be = _birdeye()
    if be is None:                                            # no calibration -> fall back to overhead frame
        ow, oh, warp = W, H, (lambda a: a)
    else:
        ow, oh = be["ow"], be["oh"]
        warp = lambda a: cv2.warpPerspective(a.astype(np.uint8), be["H"], (ow, oh), flags=cv2.INTER_NEAREST)
    walk = warp(walk_oh.astype(np.uint8)).astype(bool)
    obst = warp(obst_oh.astype(np.uint8)).astype(bool)
    # clean the walkable region so its border is a coherent polygon, not fan speckle
    wm = (walk & ~obst).astype(np.uint8) * 255
    wm = cv2.morphologyEx(wm, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    wm = cv2.morphologyEx(wm, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    walk_clean = wm > 0

    img = np.full((oh, ow, 3), 45, np.uint8)                  # unknown = dark grey
    img[obst] = (40, 40, 220)                                 # obstacle = red (BGR)
    img[walk_clean] = (70, 180, 75)                           # walkable = green
    if be is not None:                                        # 1 m metric grid
        step = max(10, int(round(be["ppm"])))
        for x in range(0, ow, step):
            cv2.line(img, (x, 0), (x, oh), (90, 90, 90), 1)
        for y in range(0, oh, step):
            cv2.line(img, (0, y), (ow, y), (90, 90, 90), 1)

    # POLYGON border of the walkable zone
    polys_m = []
    cnts, _ = cv2.findContours((walk_clean).astype(np.uint8) * 255, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in cnts:
        if cv2.contourArea(c) < (0.05 * be["ppm"] ** 2 if be else 400):   # drop specks < ~0.05 m^2
            continue
        ap = cv2.approxPolyDP(c, 0.02 * cv2.arcLength(c, True), True)
        cv2.polylines(img, [ap], True, (40, 240, 240), 2)     # yellow border
        if be is not None:                                    # convert border to metres (floor coords)
            poly_m = [[round(float(p[0][0] / be["ppm"] - be["mg"] + be["wmin"][0]), 2),
                       round(float((oh - p[0][1]) / be["ppm"] - be["mg"] + be["wmin"][1]), 2)] for p in ap]
            polys_m.append(poly_m)

    # flatbot path (warp its overhead positions to the bird's-eye canvas)
    if positions and be is not None:
        pp = cv2.perspectiveTransform(np.float32([[[px, py]] for px, py in positions]), be["H"]).reshape(-1, 2)
        for x, y in pp:
            if 0 <= x < ow and 0 <= y < oh:
                cv2.circle(img, (int(x), int(y)), 3, (255, 255, 255), -1)

    wk = float(walk_clean.sum()) / max(1, walk_clean.size)
    cv2.rectangle(img, (0, 0), (ow, 34), (20, 20, 20), -1)
    cv2.putText(img, "WALKABLE MAP (bird's-eye)", (6, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (235, 235, 235), 1, cv2.LINE_AA)
    cv2.putText(img, "green=walk red=obstacle yellow=border  %.0f%%" % (100 * wk), (6, 29),
                cv2.FONT_HERSHEY_SIMPLEX, 0.38, (200, 200, 200), 1, cv2.LINE_AA)
    cv2.imwrite(MAP_PNG, img)
    # persist the walkable polygon(s) in metres for reuse
    try:
        json.dump({"polys_m": polys_m, "ppm": (be["ppm"] if be else None),
                   "generated": time.strftime("%Y-%m-%d %H:%M:%S")}, open(os.path.join(HERE, "walkable_polygon.json"), "w"), indent=2)
    except Exception:
        pass
    return polys_m


def eff_ppm():
    """Overhead px-per-metre at the CURRENT PTZ zoom. RL_PIX_PER_M is calibrated at the home zoom, so
    it MUST be scaled by _zoom_scale() (=zoom_cur/zoom_home) or every stamp lands at the wrong radius
    whenever the camera has drifted off its home zoom."""
    try:
        return N.RL_PIX_PER_M * N._zoom_scale()
    except Exception:
        return N.RL_PIX_PER_M


def stamp(cx, cy, hx, hy, fan):
    """Fill the robot-local free fan into the overhead FREE accumulator; mark obstacle hits in OCC."""
    ppm = eff_ppm()
    th = np.arctan2(hy, hx)
    pts = [(cx, cy)]
    for bdeg, r_mm in zip(fan["bearings_deg"], fan["free_mm"]):
        r = min(r_mm / 1000.0, FREE_CAP_M) * ppm
        ang = th + BEAR_SIGN * np.radians(bdeg)
        pts.append((cx + r * np.cos(ang), cy + r * np.sin(ang)))
    poly = np.array(pts, np.int32).reshape(-1, 1, 2)
    m = np.zeros((H, W), np.uint8)
    cv2.fillPoly(m, [poly], 1)
    FREE[m > 0] += 1.0
    # obstacle hit-points (robot-local forward/left mm) -> overhead px
    for f_mm, l_mm in fan["points_fl"]:
        rr = np.hypot(f_mm, l_mm) / 1000.0
        if rr > FREE_CAP_M + 1.0:
            continue
        bang = th + BEAR_SIGN * np.arctan2(l_mm, f_mm)
        ox = int(cx + rr * ppm * np.cos(bang)); oy = int(cy + rr * ppm * np.sin(bang))
        if 0 <= ox < W and 0 <= oy < H:
            OCC[oy, ox] += 1.0


def build(margin, positions):
    """Render the 2D walkable-zone map (always), then extract a drivable polygon if one forms."""
    render_map(positions)                                     # the MAP is the product — always refresh it
    # SOLID walkable zone: close gaps between fan rays FIRST so the region is contiguous, and only
    # subtract DENSE obstacle clusters (OCC>=3, opened to drop isolated speckle) — otherwise sparse
    # obstacle points punch holes and fragment the zone (more scans -> smaller boundary).
    free = (FREE >= MIN_VOTES).astype(np.uint8) * 255
    free = cv2.morphologyEx(free, cv2.MORPH_CLOSE, np.ones((25, 25), np.uint8))
    obst = (OCC >= 3).astype(np.uint8) * 255
    obst = cv2.morphologyEx(obst, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))   # drop lone points
    obst = cv2.dilate(obst, np.ones((5, 5), np.uint8))
    free[obst > 0] = 0
    free = cv2.morphologyEx(free, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    free = cv2.morphologyEx(free, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab = cv2.connectedComponents(free)
    if n <= 1:
        return None
    # keep the component covering the most robot positions (the true drivable region we scanned from)
    best_lab, best_hits = 1, -1
    for L in range(1, n):
        hits = sum(1 for (px, py) in positions if 0 <= int(px) < W and 0 <= int(py) < H and lab[int(py), int(px)] == L)
        area = int((lab == L).sum())
        score = hits * 100000 + area
        if score > best_hits:
            best_hits, best_lab = score, L
    mask = (lab == best_lab).astype(np.uint8) * 255
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * margin + 1, 2 * margin + 1))
    mask = cv2.erode(mask, k)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    poly = max(cnts, key=cv2.contourArea)
    poly = cv2.approxPolyDP(poly, 6.0, True).reshape(-1, 2)
    area_frac = cv2.contourArea(poly.astype(np.int32)) / float(W * H)
    out = {"frame": [W, H], "poly": [[int(x), int(y)] for x, y in poly], "source": "depth-oak",
           "margin_px": margin, "area_frac": round(float(area_frac), 3),
           "n_scans": int(FREE.max()), "generated": time.strftime("%Y-%m-%d %H:%M:%S")}
    json.dump(out, open(STAGE, "w"), indent=2)       # always stage (partial-safe if flatbot browns out)
    return poly


def promote():
    """Copy the staged depth boundary onto the LIVE geofence, but only if its area is sane — so a
    partial/brownout run never replaces a good boundary with a sliver or a blown-out region."""
    try:
        d = json.load(open(STAGE))
    except Exception:
        return False
    af = d.get("area_frac", 0)
    if PROMOTE_MIN <= af <= PROMOTE_MAX and len(d.get("poly", [])) >= 4:
        json.dump(d, open(OUT, "w"), indent=2)
        print("depth-map: PROMOTED staged boundary -> live (area %.1f%%)" % (100 * af), flush=True)
        return True
    print("depth-map: NOT promoting (area %.1f%% outside [%.0f,%.0f]%% or too few verts) — live boundary kept"
          % (100 * af, 100 * PROMOTE_MIN, 100 * PROMOTE_MAX), flush=True)
    return False


_BG = {"img": None}


def save_debug(poly, positions):
    if _BG["img"] is None:                            # fetch the overhead backdrop ONCE (not per scan)
        try:
            buf = urllib.request.urlopen(N.BASE + "/api/cameras/room/snapshot", timeout=10).read()
            _BG["img"] = cv2.resize(cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_COLOR), (W, H))
        except Exception:
            _BG["img"] = np.full((H, W, 3), 40, np.uint8)
    bg = _BG["img"]
    heat = cv2.applyColorMap(np.clip(FREE / max(1.0, FREE.max()) * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_JET)
    vis = cv2.addWeighted(bg, 0.7, heat, 0.3, 0)
    ys, xs = np.where(OCC >= 2)
    for x, y in zip(xs, ys):
        cv2.circle(vis, (int(x), int(y)), 1, (0, 0, 255), -1)
    if poly is not None:
        cv2.polylines(vis, [poly.reshape(-1, 1, 2).astype(np.int32)], True, (0, 255, 0), 2)
    for px, py in positions:
        cv2.circle(vis, (int(px), int(py)), 4, (255, 255, 255), -1)
    cv2.imwrite(DBG, vis)


def scan_spot(bot, meta, scans, margin, positions, label=""):
    """Do `scans` rotate-and-scan captures from the CURRENT position (~360/scans deg apart). No goto:
    the robot only pivots in place, so it never wedges on a long drive and never leaves the view."""
    for k in range(scans):
        p = pose(bot)
        if p is None:
            print("  %s scan %d: pose not found, skip" % (label, k), flush=True)
        else:
            cx, cy, hx, hy = p
            positions.append((cx, cy))
            raw = _grab_raw(bot)
            if raw is not None:
                fan = DB.local_topdown(raw, meta)
                if fan.get("ok"):
                    stamp(cx, cy, hx, hy, fan)
                    poly = build(margin, positions)
                    save_debug(poly, positions)
                    save_acc()                        # persist so the next run keeps building on this
                    af = 0.0
                    try:
                        af = json.load(open(STAGE))["area_frac"]
                    except Exception:
                        pass
                    print("  %s scan %d @(%.0f,%.0f) h=(%.2f,%.2f) grnd=%d obst=%d -> area %.1f%%"
                          % (label, k, cx, cy, hx, hy, fan["n_ground"], fan["n_obst"], 100 * af), flush=True)
                else:
                    print("  %s scan %d: no ground plane" % (label, k), flush=True)
        # pivot ~(360/scans) deg. flatbot's in-place spin is WEAK (commanded ~45 turned ~19), so
        # apply a ~2.6x fudge; heading is re-MEASURED next scan, so exact angle doesn't matter — only
        # that consecutive scans actually face different ways for 360 coverage.
        w = 1.6
        step_rad = (6.28 / max(1, scans)) * 2.6
        N._post("/api/robots/%s/drive_twist" % bot, {"v": 0.0, "w": w})
        time.sleep(step_rad / w)
        N.stop_bot(bot); time.sleep(0.6)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bot", nargs="?", default="bot13")
    ap.add_argument("--here", action="store_true", help="scan only from the current position (no goto — safest for flatbot)")
    ap.add_argument("--spots", type=int, default=3, help="floor spots to scan from (ignored with --here)")
    ap.add_argument("--scans", type=int, default=8, help="rotate-and-scan captures per spot (~360/scans deg apart)")
    ap.add_argument("--margin", type=int, default=34)
    ap.add_argument("--reset", action="store_true", help="start a fresh map (ignore prior accumulated coverage)")
    a = ap.parse_args()
    bot = a.bot

    N.online_fleet()
    if bot not in N.KIND:
        print("depth-map: %s not online — abort" % bot, flush=True); sys.exit(1)
    if not a.reset:
        load_acc()                                    # build on prior runs' coverage
    start_keepalive(bot)                          # keep the OAK stereo pipeline warm for the whole session
    _grab_raw(bot, tries=1)                       # pre-warm (first frame pays the ~one-time pipeline build)
    meta = _meta(bot)                             # fetch AFTER warm so intrinsics come from calibration
    print("depth-map: intrinsics %s (%s)" % ({k: round(v, 1) for k, v in meta.items() if isinstance(v, float)}, meta.get("src")), flush=True)

    positions = []
    if a.here:
        print("depth-map: scan-in-place at current position (%d rotations)" % a.scans, flush=True)
        scan_spot(bot, meta, a.scans, a.margin, positions, label="here")
    else:
        spots = [(0.5, 0.55), (0.38, 0.42), (0.62, 0.42), (0.5, 0.7), (0.3, 0.6)][:a.spots]
        for si, (fx, fy) in enumerate(spots):
            tx, ty = fx * W, fy * H
            print("depth-map: spot %d/%d -> goto (%.0f,%.0f)" % (si + 1, len(spots), tx, ty), flush=True)
            try:
                N.goto(bot, tx, ty)
            except Exception as e:
                print("  goto err: %s" % e, flush=True)
            time.sleep(0.6)
            scan_spot(bot, meta, a.scans, a.margin, positions, label="spot%d" % (si + 1))
    N.stop_bot(bot)
    stop_keepalive()
    poly = build(a.margin, positions)
    save_debug(poly, positions)
    if poly is not None:
        promote()                                    # replace the live geofence only if the result is sane
    print("depth-map: DONE — %d scans, staged %s, debug %s" %
          (len(positions), STAGE if poly is not None else "NOT WRITTEN", DBG), flush=True)


if __name__ == "__main__":
    main()
