#!/usr/bin/env python3
"""Turn flatbot's onboard OAK-D stereo depth into a ROBOT-LOCAL top-down free/obstacle map.

flatbot has a low, forward-facing OAK-D. From that view the floor is one big plane and every
obstacle (desk, chair, wall, box) rises ABOVE it. We:
  1. back-project the raw depth (mm) to 3D camera points using the depth intrinsics,
  2. RANSAC-fit the FLOOR plane (dominant plane in the lower image), which also recovers the
     camera height + tilt automatically (no hand-measured mounting geometry needed),
  3. classify points: on-plane = floor(free), above-plane = obstacle,
  4. rebuild a top-down grid in the FLOOR frame (robot at origin, +forward = camera look dir
     projected onto the floor), giving a per-bearing free RANGE to the nearest obstacle.

The overhead-frame fusion (nav/make_boundary_depth.py) drives flatbot to a few poses, calls
local_topdown() at each, and stamps the free fan into the 960x540 overhead boundary map using
flatbot's overhead position + heading. Run standalone to debug on a saved frame:

    python3 nav/depth_boundary.py fb_depth_raw.png --intr 396.4,396.4,319.5,176.0 [--color fb_color.jpg]
"""
import os, json, argparse
import numpy as np

# ---- tunables (mm) ----
GROUND_TOL_MM   = 45.0     # |dist to plane| within this = floor
OBST_MIN_MM     = 70.0     # this far ABOVE the floor plane = obstacle (below = noise/floor)
OBST_MAX_MM     = 2200.0   # ignore points higher than this above floor (ceiling/lights)
MIN_RANGE_MM    = 250.0    # closer than this is unreliable (stereo min-Z / self-body)
MAX_RANGE_MM    = 5000.0   # trust ground/obstacle ranges out to here
FAN_HALF_DEG    = 45.0     # keep bearings within +/- this of straight-ahead (camera FOV useful cone)
BEARING_STEP    = 3.0      # polar bin width (deg)


def backproject(depth_mm, intr):
    """(H,W) uint16 mm -> Nx3 camera-frame points (mm), x right / y down / z forward, invalids dropped."""
    fx, fy, cx, cy = intr["fx"], intr["fy"], intr["cx"], intr["cy"]
    H, W = depth_mm.shape
    z = depth_mm.astype(np.float32)
    v, u = np.mgrid[0:H, 0:W]
    m = (z > MIN_RANGE_MM) & (z < MAX_RANGE_MM * 2.0)     # keep a bit beyond for plane fit
    z = z[m]; u = u[m].astype(np.float32); v = v[m].astype(np.float32)
    x = (u - cx) * z / fx
    y = (v - cy) * z / fy
    return np.stack([x, y, z], axis=1), m


def fit_ground(pts, iters=250, seed=0):
    """RANSAC plane fit biased to the FLOOR: seed from LOW points (large camera-frame y = downward).
    Returns (n, d) with n a unit normal oriented to point UP (toward the camera side), plane n.p = d."""
    rng = np.random.default_rng(seed)
    if len(pts) < 50:
        return None
    # candidates: the lower half of the point cloud in camera-y (y is down, so floor has the largest y)
    ylo = np.quantile(pts[:, 1], 0.55)
    cand = np.where(pts[:, 1] >= ylo)[0]
    if len(cand) < 30:
        cand = np.arange(len(pts))
    best_n, best_d, best_in = None, None, -1
    for _ in range(iters):
        s = pts[rng.choice(cand, 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        nn = np.linalg.norm(n)
        if nn < 1e-6:
            continue
        n = n / nn
        d = float(n @ s[0])
        # a floor plane is ~horizontal: its normal should be dominated by the y (up/down) axis
        if abs(n[1]) < 0.7:
            continue
        resid = np.abs(pts @ n - d)
        inl = int((resid < GROUND_TOL_MM).sum())
        if inl > best_in:
            best_in, best_n, best_d = inl, n, d
    if best_n is None:
        return None
    # least-squares refit on inliers
    resid = np.abs(pts @ best_n - best_d)
    P = pts[resid < GROUND_TOL_MM]
    if len(P) > 20000:                                 # cap SVD cost: a plane fit needs only a sample
        P = P[np.random.default_rng(seed).choice(len(P), 20000, replace=False)]
    c = P.mean(0)
    # full_matrices=False -> U is (N,3) not (N,N); without it the full SVD allocates an N*N matrix
    # (tens of GB for a dense floor) and the process explodes.
    _, _, Vt = np.linalg.svd(P - c, full_matrices=False)
    n = Vt[-1]; n /= np.linalg.norm(n)
    d = float(n @ c)
    # orient normal toward the camera (origin): n.(0-c) > 0  ->  -n.c > 0
    if (n @ (-c)) < 0:
        n = -n; d = -d
    return n, d


def local_topdown(depth_mm, intr):
    """Return the robot-local free map from one depth frame.
    {'ok', 'height_mm', 'bearings_deg':[...], 'free_mm':[...], 'points_fl':Nx2 obstacle top-down (mm,
      forward,left), 'ground_fl':Mx2}. free_mm[i] = forward range that is FREE at bearing[i]."""
    pts, _ = backproject(depth_mm, intr)
    g = fit_ground(pts)
    if g is None:
        return {"ok": False, "why": "no ground plane"}
    n, d = g
    s = pts @ n - d                       # signed height above floor (mm), + = toward camera/up
    cam_h = float(-d if (n @ np.array([0, 0, 0.0]) - d) else -d)   # camera height = dist origin->plane
    cam_h = float(abs(d))                 # |n.0 - d| = |d| since n unit
    # floor frame: forward = camera +z projected onto floor, left = n x forward
    zc = np.array([0.0, 0.0, 1.0])
    fwd = zc - (zc @ n) * n
    if np.linalg.norm(fwd) < 1e-6:
        fwd = np.array([1.0, 0.0, 0.0])
    fwd /= np.linalg.norm(fwd)
    left = np.cross(n, fwd); left /= np.linalg.norm(left)
    origin = (-d) * n                     # foot of camera on the floor (closest plane point to origin)

    rel = pts - origin
    f = rel @ fwd                         # forward distance on floor (mm)
    l = rel @ left                        # lateral (mm), + = left
    is_obst = (s > OBST_MIN_MM) & (s < OBST_MAX_MM)
    is_grnd = np.abs(s) < GROUND_TOL_MM
    valid = (f > 0) & (np.hypot(f, l) < MAX_RANGE_MM)
    bearing = np.degrees(np.arctan2(l, f))

    bins = np.arange(-FAN_HALF_DEG, FAN_HALF_DEG + BEARING_STEP, BEARING_STEP)
    bearings, free = [], []
    for b in bins:
        sel = valid & (bearing >= b) & (bearing < b + BEARING_STEP)
        rng_o = np.hypot(f[sel & is_obst], l[sel & is_obst]) if sel.any() else np.array([])
        rng_g = np.hypot(f[sel & is_grnd], l[sel & is_grnd]) if sel.any() else np.array([])
        if rng_o.size:
            fr = float(np.percentile(rng_o, 5))          # nearest obstacle (robust)
        elif rng_g.size:
            fr = float(np.percentile(rng_g, 95))         # no obstacle: free out to farthest ground seen
        else:
            continue
        bearings.append(float(b + BEARING_STEP / 2.0)); free.append(min(fr, MAX_RANGE_MM))
    obs = np.stack([f[valid & is_obst], l[valid & is_obst]], 1) if (valid & is_obst).any() else np.zeros((0, 2))
    grd = np.stack([f[valid & is_grnd], l[valid & is_grnd]], 1) if (valid & is_grnd).any() else np.zeros((0, 2))
    return {"ok": True, "height_mm": cam_h, "n_ground": int(is_grnd.sum()), "n_obst": int(is_obst.sum()),
            "bearings_deg": bearings, "free_mm": free, "points_fl": obs, "ground_fl": grd,
            "tilt_deg": float(np.degrees(np.arccos(min(1.0, abs(n[1])))))}


def _debug(depth_png, intr, color_path, out):
    import cv2
    d = cv2.imread(depth_png, cv2.IMREAD_UNCHANGED)
    r = local_topdown(d, intr)
    print(json.dumps({k: (v if not isinstance(v, np.ndarray) else "arr%d" % len(v))
                      for k, v in r.items() if k not in ("points_fl", "ground_fl")}, indent=2))
    if not r["ok"]:
        return
    # top-down canvas: 5m x 5m, robot at bottom-center looking up
    S = 500; PPM = S / (2 * MAX_RANGE_MM / 1000.0)   # px per metre
    canv = np.full((S, S, 3), 30, np.uint8)
    ox, oy = S // 2, S - 10
    def to_px(f_mm, l_mm):
        return int(ox - l_mm / 1000.0 * PPM), int(oy - f_mm / 1000.0 * PPM)
    for f_mm, l_mm in r["ground_fl"][::5]:
        cv2.circle(canv, to_px(f_mm, l_mm), 1, (90, 90, 90), -1)
    for f_mm, l_mm in r["points_fl"][::3]:
        cv2.circle(canv, to_px(f_mm, l_mm), 1, (60, 60, 230), -1)
    for bdeg, fr in zip(r["bearings_deg"], r["free_mm"]):
        a = np.radians(bdeg)
        fp = fr * np.cos(a); lp = fr * np.sin(a)
        cv2.line(canv, (ox, oy), to_px(fp, lp), (60, 200, 60), 1)
    cv2.circle(canv, (ox, oy), 5, (255, 255, 255), -1)
    cv2.imwrite(out, canv)
    print("wrote", out, "(green=free range, red=obstacle pts, grey=floor); height=%.0fmm tilt=%.1fdeg"
          % (r["height_mm"], r["tilt_deg"]))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("depth_png")
    ap.add_argument("--intr", required=True, help="fx,fy,cx,cy")
    ap.add_argument("--color", default=None)
    ap.add_argument("--out", default="topdown_debug.png")
    a = ap.parse_args()
    fx, fy, cx, cy = [float(x) for x in a.intr.split(",")]
    _debug(a.depth_png, {"fx": fx, "fy": fy, "cx": cx, "cy": cy}, a.color, a.out)
