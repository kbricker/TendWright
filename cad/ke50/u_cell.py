import ast
import dataclasses
import json
import math
import os
import re
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from cad.ke50 import u_desk as U  # noqa: E402

OUT = HERE / "u_cell.json"
CAL = REPO / "calibration.json"
CELL = REPO / "cell.json"
CAMERAS = REPO / "cameras.json"
FIRMWARE = REPO / "hardware" / "conveyor" / "firmware" / "main.py"
KE = re.compile(r"KE-\d{4}")
RAIL = re.compile(r"\brail\b")

MAP_MM = 2.0          # height-map cell; the arm's swing is checked against it
NEAR_MM = 1.0         # surface sampling of the jaws for their distance to the rails
NEAR_REACH_MM = 15.0  # how far round the jaws the rest of the U is searched at the grasp
RAIL_REACH_MM = 60.0  # and the guide rails
SWING_DEG = 1.0
SCAN_MM = 10.0        # mount-height scan step, then a golden-section search inside the best step
SCAN_TOL_MM = 1.0     # radial-margin bisection while scanning
FINAL_TOL_MM = 0.5
GOLDEN_MM = 1.0
STEP_MM = 8.0         # first radial step of a margin search; it doubles until IK fails
OUT_CAP_MM = 200.0
YAW_STEP_DEG = 0.5    # desk-fit yaw search, refined to a hundredth of this

_SOLVER = None


def _start():
    global _SOLVER
    from sim.ik import Solver
    from sim.twin import Twin
    _SOLVER = Solver(Twin(CAL))


def _margin(job):
    target, yaw, tol = job
    s = _SOLVER
    sol = s.solve(target, plumb_yaw_deg=yaw)
    if not sol.reachable:
        return {"ok": False, "ticks": sol.ticks, "residual": sol.residual_mm, "orient": sol.orient_err_deg}
    r = math.hypot(target[0], target[1])
    e = (target[0] / r, target[1] / r)
    out = {"ok": True, "ticks": sol.ticks}

    def at(d, seed):
        return s.solve((target[0] + d * e[0], target[1] + d * e[1], target[2]), seed_ticks=seed, plumb_yaw_deg=yaw)

    for key, sgn, cap in (("out", 1.0, OUT_CAP_MM), ("in", -1.0, r)):
        good, seed, step, bad = 0.0, sol.ticks, STEP_MM, None
        while bad is None and good < cap:
            d = min(good + step, cap)
            got = at(sgn * d, seed)
            if got.reachable:
                good, seed, step = d, got.ticks, 2 * step
            else:
                bad = d
        while bad is not None and bad - good > tol:
            mid = (good + bad) / 2
            got = at(sgn * mid, seed)
            if got.reachable:
                good, seed = mid, got.ticks
            else:
                bad = mid
        out[key] = good
    return out


def surface(tri, step):
    edge = np.linalg.norm(tri - np.roll(tri, 1, axis=1), axis=2).max(axis=1)
    k = np.maximum(1, np.ceil(edge / step)).astype(int)
    out = [tri.reshape(-1, 3)]
    for n in np.unique(k[k > 1]):
        ij = np.array([(i, j) for i in range(n + 1) for j in range(n + 1 - i)], float) / n
        w = np.c_[ij, 1.0 - ij.sum(axis=1)]
        out.append(np.einsum("mk,tkd->tmd", w, tri[k == n]).reshape(-1, 3))
    return np.unique(np.vstack(out), axis=0)


def tri_dist(points, tri):
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    n = np.cross(b - a, c - a)
    nn = (n * n).sum(-1)
    flat = nn > 1e-12
    best, arg = np.full(len(points), np.inf), np.full(len(points), -1)

    def seg(p, x, y):
        xy = y - x
        t = np.clip(((p - x) * xy).sum(-1) / np.maximum((xy * xy).sum(-1), 1e-12), 0.0, 1.0)
        return ((p - x - t[..., None] * xy) ** 2).sum(-1)

    for s in range(0, len(points), 256):
        p = points[s:s + 256, None, :]
        d2 = np.minimum(np.minimum(seg(p, a, b), seg(p, b, c)), seg(p, c, a))
        w = ((p - a) * n).sum(-1) / np.where(flat, nn, 1.0)
        f = p - w[..., None] * n
        inside = flat & ((np.cross(b - a, f - a) * n).sum(-1) >= 0) & ((np.cross(c - b, f - b) * n).sum(-1) >= 0) \
            & ((np.cross(a - c, f - c) * n).sum(-1) >= 0)
        d2 = np.where(inside, np.minimum(d2, w * w * nn), d2)
        k = d2.argmin(axis=1)
        best[s:s + 256], arg[s:s + 256] = np.sqrt(d2[np.arange(len(k)), k]), k
    return best, arg


_TRIS = {}


def u_tris(u, inst):
    if inst["part"] not in _TRIS:
        _TRIS[inst["part"]] = U.tris(u["k63"], inst["part"])
    t = inst["t"]
    return _TRIS[inst["part"]] @ t[:3, :3].T + t[:3, 3]


def code(u, inst):
    name = u["k63"].parts[inst["part"]]["name"]
    m = KE.match(name)
    return m.group(0) if m else U.describe(name)["item"]


def height_map(u, lo, size):
    n = int(math.ceil(size / MAP_MM))
    best, who = np.full(n * n, -np.inf), np.full(n * n, -1)
    for k, inst in enumerate(u["insts"]):
        if (inst["hi"][:2] < lo).any() or (inst["lo"][:2] > lo + size).any():
            continue
        p = surface(u_tris(u, inst), MAP_MM)
        ix = np.floor((p[:, :2] - lo) / MAP_MM).astype(int)
        ok = ((ix >= 0) & (ix < n)).all(axis=1)
        if not ok.any():
            continue
        tmp = np.full(n * n, -np.inf)
        np.maximum.at(tmp, ix[ok, 0] * n + ix[ok, 1], p[ok, 2] - u["floor"])
        up = tmp > best
        best[up], who[up] = tmp[up], k
    # each surface point lies within one cell of a sample, so a cell takes the highest of its neighbourhood
    pad = np.pad(best.reshape(n, n), 1, constant_values=-np.inf)
    padw = np.pad(who.reshape(n, n), 1, constant_values=-1)
    h, w = np.full((n, n), -np.inf), np.full((n, n), -1)
    for dx in range(3):
        for dy in range(3):
            s, sw = pad[dx:dx + n, dy:dy + n], padw[dx:dx + n, dy:dy + n]
            up = s > h
            h[up], w[up] = s[up], sw[up]
    return {"lo": lo, "n": n, "h": h, "who": w}


def under(hm, xy):
    ix = np.floor((xy - hm["lo"]) / MAP_MM).astype(int)
    ok = ((ix >= 0) & (ix < hm["n"])).all(axis=1)
    h, w = np.full(len(xy), -np.inf), np.full(len(xy), -1)
    h[ok], w[ok] = hm["h"][ix[ok, 0], ix[ok, 1]], hm["who"][ix[ok, 0], ix[ok, 1]]
    return h, w, ok


def finite(x):
    if isinstance(x, dict):
        return {k: finite(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [finite(v) for v in x]
    if isinstance(x, float) and not math.isfinite(x):
        return None
    return x


def wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


def heading(v):
    return math.degrees(math.atan2(v[1], v[0]))


def unit(v):
    return np.asarray(v, float) / np.linalg.norm(v)


def path_under(hm, m1, r_lo, r_hi, theta, half):
    n = hm["n"]
    c = hm["lo"] + (np.indices((n, n)).reshape(2, -1).T + 0.5) * MAP_MM - m1
    r = np.hypot(c[:, 0], c[:, 1])
    a = np.degrees(np.arctan2(c[:, 1], c[:, 0]))
    m = (r >= r_lo) & (r <= r_hi) & (np.abs(wrap(a - theta)) <= half)
    h, w = hm["h"].reshape(-1)[m], hm["who"].reshape(-1)[m]
    top = int(np.argmax(h))
    return {"top": float(h[top]), "who": int(w[top]), "share": float(np.isfinite(h).mean())}


def read_inputs(layout, u):
    cfg = layout["cell"]
    bom = json.loads(U.BOM.read_text(encoding="utf-8"))
    motor = next(v for k, v in bom["bought"].items() if k.startswith(U.MOTOR_SET[0]))
    rpm = float(re.search(r"([\d.]+)\s*RPM", motor["spec"]).group(1))
    cams = json.loads(CAMERAS.read_text(encoding="utf-8"))["cameras"]
    cam = next(c for c in cams if c["name"] == cfg["line"]["camera"])
    rate = next(n.value.value for n in ast.parse(FIRMWARE.read_text(encoding="utf-8")).body
                if isinstance(n, ast.Assign) and any(getattr(t, "id", None) == "RATE_HZ" for t in n.targets))
    rails = sorted(k for k, v in bom["printed"].items() if RAIL.search(v[0]))
    return {"rpm": rpm, "top_mm_s": rpm * 2 * math.pi * u["r_drive"] / 60.0, "camera_fps": float(cam["solo"]["fps"]),
            "firmware_hz": int(rate), "firmware_period_s": (1000 // int(rate)) / 1000.0, "rails": rails}


def line_values(cfg, top, fps):
    # every number the line runs by, refused outside its physical domain as the layout loads, never clamped, each
    # refused value named: the speed above 0 and at most the motor's top speed; the ramp, the detection rate, the line
    # camera's frame rate and each camera's own detection rate above 0; the capture frames a whole number from 1, as a
    # frame takes a camera frame period at least to reach the detector; the missed frames a whole number from 0; the
    # face clearance 0 or more. A number is an int or a float, never a bool, and finite
    ln, real = cfg["line"], (int, float)
    v, a, det, cap, miss, face = (ln[k] for k in ("speed_mm_s", "ramp_mm_s2", "detect_fps", "capture_frames",
                                                  "missed_frames", "face_clear_mm"))
    rules = [("the line's speed_mm_s", v, type(v) in real and 0.0 < v <= top,
              f"above 0 and at most the motor's top speed, {top:.2f} mm/s"),
             ("the line's ramp_mm_s2", a, type(a) in real and 0.0 < a < math.inf, "above 0"),
             ("the line's detect_fps", det, type(det) in real and 0.0 < det < math.inf, "above 0"),
             ("the line camera's frame rate", fps, type(fps) in real and 0.0 < fps < math.inf, "above 0"),
             ("the line's capture_frames", cap, type(cap) is int and cap >= 1, "a whole number from 1"),
             ("the line's missed_frames", miss, type(miss) is int and miss >= 0, "a whole number from 0"),
             ("the line's face_clear_mm", face, type(face) in real and 0.0 <= face < math.inf, "0 or more")]
    rules += [(f"camera {n}'s detect_fps", c["detect_fps"],
               type(c["detect_fps"]) in real and 0.0 < c["detect_fps"] < math.inf, "above 0")
              for n, c in cfg["cameras"].items() if isinstance(c, dict) and "detect_fps" in c]
    bad = [f"{name}, {x!r}, is not {domain}" for name, x, ok, domain in rules if not ok]
    if bad:
        raise SystemExit("the layout is refused, never clamped: " + "; ".join(bad))


def stop_zone(cfg, inp, u):
    ln, b = cfg["line"], cfg["block_mm"]
    line_values(cfg, inp["top_mm_s"], inp["camera_fps"])
    v, a = ln["speed_mm_s"], ln["ramp_mm_s2"]
    # along the chain the block reaches out to its corners: its half-length at the largest yaw the cell accepts
    psi = math.radians(cfg["offsets"]["yaw_deg"])
    half = b / 2 * (math.cos(psi) + math.sin(psi))
    t_det = 1.0 / ln["detect_fps"]
    t_cap = ln["capture_frames"] / inp["camera_fps"]
    delay = t_cap + t_det + inp["firmware_period_s"]
    zone = v * t_det * (1 + ln["missed_frames"])
    cap = 2 * cfg["offsets"]["along_mm"] / (t_det * (1 + ln["missed_frames"]))
    if v > cap:
        raise SystemExit(f"line speed {v} mm/s is over the {cap:.1f} mm/s at which the stop zone outgrows "
                         f"the grasp's along-chain offset")
    stop = v * delay + v * v / (2 * a)
    pick = ln["face_clear_mm"] + half + zone / 2
    trig = pick + zone / 2 + stop
    straight = U.seg_len(u["segs"][0])
    return {"speed_mm_s": v, "speed_cap_mm_s": cap, "motor_top_mm_s": inp["top_mm_s"],
            "capture_s": t_cap, "detect_s": t_det, "firmware_s": inp["firmware_period_s"], "delay_s": delay,
            "coast_mm": v * v / (2 * a), "stop_mm": stop, "zone_mm": zone,
            "pick_mm": pick, "zone_from_mm": pick - zone / 2, "zone_to_mm": pick + zone / 2, "trigger_mm": trig,
            "block_half_mm": half, "overrun_face_mm": pick - zone / 2 - half, "straight_mm": straight,
            "on_straight": pick - zone / 2 - half >= ln["face_clear_mm"] - 1e-9 and trig + half <= straight}


def arm_model():
    import mujoco
    from sim.ik import Solver
    from sim.twin import BASE_BODY, TOOL_BODY, WRIST_BODY, Twin

    twin = Twin(CAL)
    solver = Solver(twin)
    m = twin.model
    bid = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n) for n in (BASE_BODY, TOOL_BODY, WRIST_BODY)}
    j1 = m.jnt_bodyid[twin._jid[1]]

    def below(b, top):
        while b > 0 and b != top:
            b = m.body_parentid[b]
        return b == top

    visual = [g for g in range(m.ngeom) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
              and m.geom_contype[g] == 0 and m.geom_conaffinity[g] == 0]
    arm = {"mj": mujoco, "twin": twin, "solver": solver, "m": m, "d": mujoco.MjData(m), "cache": {},
           "base": [g for g in visual if m.geom_bodyid[g] == bid[BASE_BODY]],
           "moving": [g for g in visual if below(m.geom_bodyid[g], j1)],
           "jaws": [g for g in visual if m.geom_bodyid[g] in (bid[WRIST_BODY], bid[TOOL_BODY])],
           "moving_jaw": [g for g in visual if m.geom_bodyid[g] == bid[TOOL_BODY]],
           "origin": solver.rig._origin * 1000.0}
    c1 = twin.cals[1]
    q0 = twin.qpos_of(1, c1.frame.tick(0.0))[0]
    q_mid = (twin.qpos_of(1, c1.min)[0] + twin.qpos_of(1, c1.max)[0]) / 2
    fk(arm, {i: c.rest for i, c in twin.cals.items()})
    turn = math.copysign(1.0, arm["d"].xaxis[twin._jid[1]][2])
    arm["reach_yaw"] = twin.reach_yaw_deg()
    arm["reach_mid"] = arm["reach_yaw"] + turn * math.degrees(q_mid - q0)
    return arm


def fk(arm, ticks):
    arm["d"].qpos[:] = arm["solver"]._qpos_for(ticks)
    arm["mj"].mj_forward(arm["m"], arm["d"])


def samples(arm, g, step):
    key = (g, step)
    if key not in arm["cache"]:
        m = arm["m"]
        i = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[i]:m.mesh_vertadr[i] + m.mesh_vertnum[i]] * 1000.0
        f = m.mesh_face[m.mesh_faceadr[i]:m.mesh_faceadr[i] + m.mesh_facenum[i]]
        arm["cache"][key] = surface(v[f], step)
    return arm["cache"][key]


def points(arm, geoms, step):
    d = arm["d"]
    return np.vstack([d.geom_xpos[g] * 1000.0 + samples(arm, g, step) @ d.geom_xmat[g].reshape(3, 3).T
                      for g in geoms]) - arm["origin"]


def site_axes(arm):
    site, axes = arm["solver"]._grasp_frame()[:2]
    d = arm["d"]
    r = d.site_xmat[site].reshape(3, 3)
    a, c = r @ axes[:, 0], r @ axes[:, 1]
    return d.site_xpos[site] * 1000.0 - arm["origin"], a, c, np.cross(a, c)


def rest_with(arm, **ticks):
    t = {i: c.rest for i, c in arm["twin"].cals.items()}
    t.update({int(k[1:]): v for k, v in ticks.items()})
    return t


def tip_depth(arm):
    c6 = arm["twin"].cals[6]
    best = -math.inf
    for tick in np.linspace(c6.frame.closed_tick, c6.frame.open_tick, 25).round().astype(int):
        fk(arm, rest_with(arm, j6=int(tick)))
        s, a, _, _ = site_axes(arm)
        best = max(best, float(((points(arm, arm["jaws"], MAP_MM) - s) @ a).max()))
    return best


def grasp_tick(arm, w, below, above):
    c6 = arm["twin"].cals[6]

    def gap(tick):
        fk(arm, rest_with(arm, j6=int(tick)))
        s, a, c, b = site_axes(arm)
        rel = points(arm, arm["moving_jaw"], NEAR_MM) - s
        m = (np.abs(rel @ b) <= w / 2) & (rel @ a <= below) & (rel @ a >= -above)
        return float(-(rel[m] @ c).max()) if m.any() else math.inf

    lo, hi = c6.frame.closed_tick, c6.frame.open_tick
    if gap(hi) < w:
        raise SystemExit(f"the jaws open only {gap(hi):.1f} mm, short of the {w} mm block")
    while abs(hi - lo) > 1:
        mid = (lo + hi) // 2
        if gap(mid) < w:
            lo = mid
        else:
            hi = mid
    return int(hi), gap(hi)


def base_extent(arm, along):
    fk(arm, rest_with(arm))
    p = points(arm, arm["base"], MAP_MM)[:, :2] @ along
    return float(p.min()), float(p.max())


def make_targets(cfg, geo, z_grip, z_lift, h):
    off, b = cfg["offsets"], cfg["block_mm"]
    rot = U.rot_z(geo["phi"])[:2, :2]
    jobs = []
    for end in ("pick", "place"):
        c0, tdir = geo[end], geo[end + "_dir"]
        out_dir = unit(c0 - geo["m1"])
        chain = heading(rot @ tdir)
        for stage, z in (("grip", z_grip), ("lift", z_lift)):
            for da in (-off["along_mm"], 0.0, off["along_mm"]):
                for dc in (-off["across_mm"], 0.0, off["across_mm"]):
                    for psi in (-off["yaw_deg"], 0.0, off["yaw_deg"]):
                        c = c0 + da * tdir + dc * out_dir
                        cr = rot @ (c - geo["m1"])
                        yaw = chain + psi
                        yaw += 90.0 * round((heading(cr) + 90.0 - yaw) / 90.0)
                        site = cr + b / 2 * np.array([math.cos(math.radians(yaw)), math.sin(math.radians(yaw))])
                        jobs.append({"end": end, "stage": stage, "along": da, "across": dc, "psi": psi,
                                     "centre": c, "yaw": yaw, "target": (float(site[0]), float(site[1]), z - h)})
    return jobs


def evaluate(pool, cfg, geo, z_grip, z_lift, h, tol):
    jobs = make_targets(cfg, geo, z_grip, z_lift, h)
    res = list(pool.map(_margin, [(j["target"], j["yaw"], tol) for j in jobs]))
    worst = min((min(r["out"], r["in"]) if r["ok"] else -math.inf) for r in res)
    return {"h": h, "jobs": jobs, "res": res, "worst": worst}


def search_height(pool, cfg, geo, z_grip, z_lift):
    scan, h, best = [], z_lift, None
    while len(scan) < 60:
        e = evaluate(pool, cfg, geo, z_grip, z_lift, h, SCAN_TOL_MM)
        scan.append((h, e["worst"]))
        print(f"  m1 {h:6.1f} mm above the desk: worst margin {e['worst']:7.1f} mm", flush=True)
        if best is None or e["worst"] > best[1]:
            best = (h, e["worst"])
        elif (len(scan) >= 4 and all(w < s for (_, w), (_, s) in zip(scan[-3:], scan[-4:-1]))) \
                or (math.isinf(e["worst"]) and math.isfinite(best[1])):
            break
        h += SCAN_MM
    if not math.isfinite(best[1]) or best[1] <= 0:
        raise SystemExit(f"no mount height gives positive plumb margins everywhere: best {best[1]:.1f} mm "
                         f"at m1 {best[0]:.1f} mm above the desk")
    g = (math.sqrt(5) - 1) / 2
    lo, hi = best[0] - SCAN_MM, best[0] + SCAN_MM
    x1, x2 = hi - g * (hi - lo), lo + g * (hi - lo)
    f1 = evaluate(pool, cfg, geo, z_grip, z_lift, x1, FINAL_TOL_MM)
    f2 = evaluate(pool, cfg, geo, z_grip, z_lift, x2, FINAL_TOL_MM)
    seen = [f1, f2]
    while hi - lo > GOLDEN_MM:
        if f1["worst"] >= f2["worst"]:
            hi, x2, f2 = x2, x1, f1
            x1 = hi - g * (hi - lo)
            f1 = evaluate(pool, cfg, geo, z_grip, z_lift, x1, FINAL_TOL_MM)
            seen.append(f1)
        else:
            lo, x1, f1 = x1, x2, f2
            x2 = lo + g * (hi - lo)
            f2 = evaluate(pool, cfg, geo, z_grip, z_lift, x2, FINAL_TOL_MM)
            seen.append(f2)
    return max(seen, key=lambda e: e["worst"]), scan


def jaw_clearance(arm, u, geo, final, tick6, rails, z_off):
    near = [(i, code(u, i)) for i in u["insts"] if i["role"] != "chain"]
    worst, other = None, [NEAR_REACH_MM, None]
    for job, r in zip(final["jobs"], final["res"]):
        if job["stage"] != "grip" or not r["ok"]:
            continue
        fk(arm, {**r["ticks"], 6: tick6})
        p = to_u(geo, points(arm, arm["jaws"], NEAR_MM), z_off)
        lo, hi = p.min(axis=0), p.max(axis=0)
        best = {"rail": [RAIL_REACH_MM, None], "other": [NEAR_REACH_MM, None]}
        boxes = sorted(((float(np.linalg.norm(np.maximum(0.0, np.maximum(i["lo"] - hi, lo - i["hi"])))), i, c)
                        for i, c in near), key=lambda x: x[0])
        for gap, inst, c in boxes:
            kind = "rail" if c in rails else "other"
            reach = best[kind][0]
            if gap >= max(best["rail"][0], best["other"][0]):
                break
            if gap >= reach:
                continue
            t = u_tris(u, inst)
            t = t[((t.max(axis=1) >= lo - reach) & (t.min(axis=1) <= hi + reach)).all(axis=1)]
            if not len(t):
                continue
            q = p[((p >= t.min(axis=(0, 1)) - reach) & (p <= t.max(axis=(0, 1)) + reach)).all(axis=1)]
            if len(q):
                d = float(tri_dist(q, t)[0].min())
                if d < reach:
                    best[kind] = [d, c]
        row = {"end": job["end"], "along": job["along"], "across": job["across"], "psi": job["psi"],
               "rail_mm": best["rail"][0], "rail": best["rail"][1]}
        if worst is None or row["rail_mm"] < worst["rail_mm"]:
            worst = row
        if best["other"][0] < other[0]:
            other = best["other"]
    return {**worst, "rail_mm": worst["rail_mm"] if worst["rail"] else None,
            "other_mm": other[0] if other[1] else None, "other": other[1]}


def to_u(geo, p_rig, z_off):
    rot = U.rot_z(-geo["phi"])[:2, :2]
    return np.c_[p_rig[:, :2] @ rot.T + geo["m1"], p_rig[:, 2] + z_off]


def swing_clearance(arm, u, geo, hm, final, tick6, cfg, block_bottom):
    b = cfg["block_mm"]
    a_pick = heading(geo["pick"] - geo["m1"])
    ccw = (heading(geo["place"] - geo["m1"]) - a_pick) % 360.0
    sgn, sweep = (1.0, ccw) if (geo["theta"] - a_pick) % 360.0 < ccw else (-1.0, 360.0 - ccw)
    grid = np.arange(-b / 2, b / 2 + 1e-9, MAP_MM / 2)
    face = np.array([(x, y) for x in grid for y in grid])
    floor_z = u["floor"]
    hi_u = float(np.nanmax(np.where(np.isfinite(hm["h"]), hm["h"], np.nan)))
    out = {"block": (math.inf, None), "arm": (math.inf, None)}
    for job, r in zip(final["jobs"], final["res"]):
        if job["end"] != "pick" or job["stage"] != "lift" or not r["ok"]:
            continue
        fk(arm, {**r["ticks"], 6: tick6})
        arm_p = to_u(geo, points(arm, arm["moving"], MAP_MM), floor_z + geo["h"])
        yaw_u = math.radians(job["yaw"] - geo["phi"])
        rot = np.array([[math.cos(yaw_u), -math.sin(yaw_u)], [math.sin(yaw_u), math.cos(yaw_u)]])
        blk = np.c_[face @ rot.T + job["centre"], np.full(len(face), block_bottom + floor_z)]
        for name, p in (("block", blk), ("arm", arm_p)):
            # a point can't come closer than its height over the U's top, so only points within the gap already
            # found at the start of the swing need sweeping
            bound = min(out[name][0], float((p[:, 2] - floor_z - under(hm, p[:, :2])[0]).min()))
            p = p[p[:, 2] - floor_z - hi_u <= bound]
            if not len(p):
                continue
            rel = p[:, :2] - geo["m1"]
            for ang in np.arange(0.0, sweep + 1e-9, SWING_DEG):
                c, s = math.cos(math.radians(sgn * ang)), math.sin(math.radians(sgn * ang))
                xy = rel @ np.array([[c, s], [-s, c]]) + geo["m1"]
                h, w, ok = under(hm, xy)
                gap = p[:, 2] - floor_z - h
                k = int(np.argmin(gap))
                if gap[k] < out[name][0]:
                    out[name] = (float(gap[k]), code(u, u["insts"][w[k]]) if w[k] >= 0 else None, float(ang))
    return out, sweep


def swept_inside(cfg, cell, u, geo, desk):
    # the block's footprint over its whole swing from pick to place, measured inside the table's outline the way
    # u_desk's fit measures the U: each point's depth inside the surface that holds it best
    mm = cell.bench.to_m * 1000.0
    b = cfg["block_mm"]
    a_pick = heading(geo["pick"] - geo["m1"])
    ccw = (heading(geo["place"] - geo["m1"]) - a_pick) % 360.0
    sgn, sweep = (1.0, ccw) if (geo["theta"] - a_pick) % 360.0 < ccw else (-1.0, 360.0 - ccw)
    grid = np.arange(-b / 2, b / 2 + 1e-9, MAP_MM / 2)
    face = np.array([(x, y) for x in grid for y in grid])
    ang = np.radians(sgn * np.arange(0.0, sweep + 1e-9, SWING_DEG))[:, None]
    on_desk = U.rot_z(desk["u_yaw_deg"] - heading(u["travel"]))[:2, :2]
    at = np.array([desk["x"], desk["y"]]) * mm
    rects = np.array([s.corners() for s in cell.bench.surfaces]) * mm
    worst = math.inf
    for job in make_targets(cfg, geo, 0.0, 0.0, 0.0):
        if job["end"] != "pick" or job["stage"] != "lift":
            continue
        yaw_u = math.radians(job["yaw"] - geo["phi"])
        rot = np.array([[math.cos(yaw_u), -math.sin(yaw_u)], [math.sin(yaw_u), math.cos(yaw_u)]])
        rel = face @ rot.T + job["centre"] - geo["m1"]
        x = rel[:, 0] * np.cos(ang) - rel[:, 1] * np.sin(ang)
        y = rel[:, 0] * np.sin(ang) + rel[:, 1] * np.cos(ang)
        d = (np.c_[x.ravel(), y.ravel()] @ on_desk.T + at)[:, None, :]
        depth = np.minimum.reduce([d[..., 0] - rects[:, 0], rects[:, 2] - d[..., 0],
                                   d[..., 1] - rects[:, 1], rects[:, 3] - d[..., 1]]).max(axis=1)
        worst = min(worst, float(depth.min()))
    return worst


def desk_fit(cfg, cell, u, geo):
    mm = cell.bench.to_m * 1000.0
    ec = cfg["desk"]["edge_clear_mm"]
    pts = np.vstack([i["plan"] for i in u["insts"]]) - geo["m1"]
    top_run = heading(u["travel"])
    here = np.array([cell.arm_x, cell.arm_y]) * mm
    arm_off = geo["theta"] - top_run - (geo["reach_mid"] - geo["reach_yaw"])

    def best_at(yaws):
        found = []
        for yaw in yaws:
            q = pts @ U.rot_z(yaw - top_run)[:2, :2].T
            for s in cell.bench.surfaces:
                x0, y0, x1, y1 = (v * mm for v in s.corners())
                lo = np.array([x0 + ec - q[:, 0].min(), y0 + ec - q[:, 1].min()])
                hi = np.array([x1 - ec - q[:, 0].max(), y1 - ec - q[:, 1].max()])
                if (lo > hi).any():
                    continue
                p = np.clip(here, lo, hi)
                found.append((float(np.linalg.norm(p - here)), abs(wrap(yaw + arm_off - cell.arm_yaw_deg)), yaw, p))
        return found

    found = best_at(np.arange(0.0, 360.0, YAW_STEP_DEG))
    if not found:
        raise SystemExit("the U fits on no table surface at any heading")
    same = best_at([cell.arm_yaw_deg - arm_off])
    same = min(f[0] for f in same) if same else None
    d0 = min(f[0] for f in found)
    yaw0 = min((f for f in found if f[0] <= d0 + 0.5), key=lambda f: f[1])[2]
    fine = best_at(np.arange(yaw0 - YAW_STEP_DEG, yaw0 + YAW_STEP_DEG + 1e-9, YAW_STEP_DEG / 100))
    d1 = min(f[0] for f in fine)
    moved, _, yaw, p = min((f for f in fine if f[0] <= d1 + 0.5), key=lambda f: f[1])
    placed = dataclasses.replace(cell, arm_x=float(p[0] / mm), arm_y=float(p[1] / mm))
    check = U.fit(placed, u, U.place(u, placed.arm_x * mm, placed.arm_y * mm, float(yaw), geo["m1_along"]))
    return {"moved_mm": moved, "u_yaw_deg": float(yaw), "x": float(p[0] / mm), "y": float(p[1] / mm),
            "arm_yaw_deg": float(wrap(yaw + arm_off)), "off_table_mm": float(check["off_table"]),
            "inside_mm": float(check["inside"]), "units": cell.bench.units, "to_m": cell.bench.to_m,
            "kept": moved < 1e-6, "moved_keeping_arm_yaw_mm": same}


def bolt_features(u, geo, window):
    out = {}
    for leg, roles in (("drive", ("drive", "stand", "insertion")), ("idler", ("idler", "idler insertion"))):
        line = geo["pick"] if leg == "drive" else geo["place"]
        rows = []
        for inst in u["insts"]:
            name = u["k63"].parts[inst["part"]]["name"]
            if inst["role"] not in roles or not U.FASTENER.search(name):
                continue
            c = (inst["lo"] + inst["hi"]) / 2
            s = float((c[:2] - line) @ geo["side_dir"])
            rows.append({"item": U.describe(name)["item"], "along_mm": round(s, 1),
                         "height_mm": round(float(c[2] - u["floor"]), 1)})
        inside = [r for r in rows if window[0] <= r["along_mm"] <= window[1]]
        out[leg] = {"in_window": len(inside), "nearest": sorted(rows, key=lambda r: abs(r["along_mm"]))[:3]}
    return out


def main() -> int:
    t0 = time.time()
    from hardware.units import DEG_PER_TICK
    from sim.bench_scene import load_cell

    layout = json.loads(U.LAYOUT.read_text(encoding="utf-8"))
    cfg = layout["cell"]
    b = cfg["block_mm"]
    u = U.compose(layout)
    inp = read_inputs(layout, u)
    zone = stop_zone(cfg, inp, u)

    t = u["travel"]
    n = np.array([-t[1], t[0]])
    lat = U.cross2(t, u["segs"][-1][2] - u["drive_xy"])
    pick = U.at(u["segs"], zone["pick_mm"])[0]
    place = pick + lat * n
    m1 = U.centre_line(u, -zone["pick_mm"])
    idler_end = float((u["segs"][-1][2] - place) @ t)
    geo = {"pick": pick, "place": place, "m1": m1, "pick_dir": t, "place_dir": -t, "m1_along": -zone["pick_mm"]}

    arm = arm_model()
    twin = arm["twin"]
    geo["reach_mid"], geo["reach_yaw"] = arm["reach_mid"], arm["reach_yaw"]
    m1_plane = float(arm["origin"][2])
    d_tip = tip_depth(arm)
    chain_top = float(u["chain_top"] - u["floor"])
    z_grip = chain_top + cfg["grip"]["tip_clear_mm"] + d_tip
    below = cfg["grip"]["tip_clear_mm"] + d_tip
    tick6, gap6 = grasp_tick(arm, b, below, b - below)

    radius = float(np.linalg.norm(pick - m1))
    hm = height_map(u, m1 - (radius + 150.0), 2 * (radius + 150.0))
    ext = math.degrees((cfg["offsets"]["along_mm"] + b / math.sqrt(2)) / (radius - cfg["offsets"]["across_mm"]))
    r_lo = radius - cfg["offsets"]["across_mm"] - b / math.sqrt(2)
    r_hi = radius + cfg["offsets"]["across_mm"] + b / math.sqrt(2)
    cell = load_cell(CELL)
    ec = cfg["desk"]["edge_clear_mm"]
    sides = {}
    for side, d in (("bends", -t), ("mouth", t)):
        s = path_under(hm, m1, r_lo, r_hi, heading(d), 90.0 + ext)
        s["over"] = code(u, u["insts"][s["who"]])
        g = {**geo, "theta": heading(d), "phi": geo["reach_mid"] - heading(d)}
        s["desk"] = desk_fit(cfg, cell, u, g)
        s["table"] = swept_inside(cfg, cell, u, g, s["desk"])
        sides[side] = s
        print(f"toward the {side}: the block's swing passes over at most {s['top']:.1f} mm ({s['over']}), the U lies "
              f"under {100 * s['share']:.0f}% of its band, and its swept path is at worst {abs(s['table']):.1f} mm "
              f"{'inside' if s['table'] >= 0 else 'OUTSIDE'} the table edge", flush=True)
    on = [k for k in sides if sides[k]["table"] >= ec]
    if not on:
        raise SystemExit(f"neither side keeps the block's swing {ec:.0f} mm inside the table edge; the U stays where "
                         f"it fits and the cell needs a decision")
    tie = len(on) == 2 and abs(sides["bends"]["top"] - sides["mouth"]["top"]) <= MAP_MM
    side = (on[0] if len(on) == 1 else min(on, key=lambda k: sides[k]["share"]) if tie
            else min(on, key=lambda k: sides[k]["top"]))
    other = "mouth" if side == "bends" else "bends"
    if len(on) == 1:
        why = (f"only that way does the block's swing stay on the table, {sides[side]['table']:.1f} mm inside its "
               f"edge, where toward the {other} it reaches {abs(sides[other]['table']):.1f} mm "
               f"{'inside' if sides[other]['table'] >= 0 else 'beyond'} it, short of the {ec:.0f} mm clearance")
    elif tie:
        why = (f"the highest part under the block's swing is the same either way ({sides[side]['top']:.1f} mm, "
               f"{sides[side]['over']}), and toward the {side} the U lies under {100 * sides[side]['share']:.0f}% "
               f"of the swept band against {100 * sides[other]['share']:.0f}% toward the {other}")
    else:
        why = (f"the block's swing passes over at most {sides[side]['top']:.1f} mm ({sides[side]['over']}) toward "
               f"the {side} against {sides[other]['top']:.1f} mm ({sides[other]['over']}) toward the {other}, "
               f"so the lift is lower")
    geo["side"] = side
    geo["side_dir"] = -t if side == "bends" else t
    geo["theta"] = heading(geo["side_dir"])
    geo["phi"] = geo["reach_mid"] - geo["theta"]
    path_top = sides[side]["top"]
    block_bottom = path_top + cfg["lift"]["clear_mm"]
    z_lift = block_bottom + below

    print(f"stop zone: {zone['speed_mm_s']:.0f} mm/s (cap {zone['speed_cap_mm_s']:.1f}, motor top "
          f"{zone['motor_top_mm_s']:.1f}); delay {1000 * zone['delay_s']:.0f} ms = capture "
          f"{1000 * zone['capture_s']:.0f} + detect {1000 * zone['detect_s']:.0f} + firmware "
          f"{1000 * zone['firmware_s']:.0f}; stop {zone['stop_mm']:.1f} mm (coast {zone['coast_mm']:.1f})", flush=True)
    print(f"  zone {zone['zone_mm']:.2f} mm long; pick {zone['pick_mm']:.2f} mm before the turn-down, trigger "
          f"{zone['trigger_mm']:.2f}, overrun limit {zone['zone_from_mm']:.2f} (face {zone['overrun_face_mm']:.1f} mm "
          f"short)", flush=True)
    print(f"  the block at the zone's edge, turned {cfg['offsets']['yaw_deg']:g} deg, reaches "
          f"{zone['block_half_mm']:.2f} mm along the chain and clears the turn-down by "
          f"{zone['overrun_face_mm']:.2f} mm (face_clear_mm {cfg['line']['face_clear_mm']:g})", flush=True)
    print(f"heading: j1 mid-travel toward the {side}: {why}", flush=True)
    print(f"heights above the desk: chain top {chain_top:.1f}, grip site {z_grip:.1f} (tips {d_tip:.1f} below it), "
          f"swing top {path_top:.1f}, lift site {z_lift:.1f}; jaws open {gap6:.1f} mm at j6 {tick6}", flush=True)

    with ProcessPoolExecutor(max_workers=os.cpu_count(), initializer=_start) as pool:
        final, scan = search_height(pool, cfg, geo, z_grip, z_lift)
    h = final["h"]
    geo["h"] = h

    c1, c5 = twin.cals[1], twin.cals[5]

    def travel_left(cal, tick):
        return min(tick - min(cal.min, cal.max), max(cal.min, cal.max) - tick) * DEG_PER_TICK

    rows = []
    for job, r in zip(final["jobs"], final["res"]):
        rows.append({"end": job["end"], "stage": job["stage"], "along_mm": job["along"], "across_mm": job["across"],
                     "yaw_deg": job["psi"], "ok": r["ok"],
                     "out_mm": round(r.get("out", -1.0), 1), "in_mm": round(r.get("in", -1.0), 1),
                     "j1_deg": round(c1.frame.deg(r["ticks"][1]), 2),
                     "j1_left_deg": round(travel_left(c1, r["ticks"][1]), 2),
                     "j5_deg": round(c5.frame.deg(r["ticks"][5]), 2),
                     "j5_left_deg": round(travel_left(c5, r["ticks"][5]), 2)})
    nominal = {(r["end"], r["stage"]): r for r in rows if r["along_mm"] == r["across_mm"] == r["yaw_deg"] == 0.0}

    jaws = jaw_clearance(arm, u, geo, final, tick6, set(inp["rails"]), u["floor"] + h)
    swing, sweep = swing_clearance(arm, u, geo, hm, final, tick6, cfg, block_bottom)

    desk = sides[side]["desk"]
    rise = (h - m1_plane) / 1000.0 / cell.bench.to_m
    win = base_extent(arm, np.array([math.cos(math.radians(geo["reach_mid"])),
                                     math.sin(math.radians(geo["reach_mid"]))]))
    bolts = bolt_features(u, geo, win)
    cond2 = all(v["in_window"] > 0 for v in bolts.values())

    print(f"mount: m1 {h:.1f} mm above the desk, base {h - m1_plane:.1f} mm up (m1 sits {m1_plane:.1f} above it); "
          f"worst margin {final['worst']:.1f} mm", flush=True)
    print("plumb IK margins, out/in mm, by yaw (rows) and along,across offset (columns):")
    combos = [(a, c) for a in (-cfg["offsets"]["along_mm"], 0.0, cfg["offsets"]["along_mm"])
              for c in (-cfg["offsets"]["across_mm"], 0.0, cfg["offsets"]["across_mm"])]
    print("  " + " " * 17 + "".join(f"{a:+3.0f},{c:+3.0f}".rjust(13) for a, c in combos))
    for end in ("pick", "place"):
        for stage in ("grip", "lift"):
            for psi in (-cfg["offsets"]["yaw_deg"], 0.0, cfg["offsets"]["yaw_deg"]):
                cells = []
                for a, c in combos:
                    r = next(x for x in rows if (x["end"], x["stage"], x["along_mm"], x["across_mm"], x["yaw_deg"])
                             == (end, stage, a, c, psi))
                    cells.append((f"{r['out_mm']:.1f}/{r['in_mm']:.1f}" if r["ok"] else "FAIL").rjust(13))
                print(f"  {end:5} {stage:4} {psi:+4.0f} deg" + "".join(cells))
    j1_lo, j1_hi = sorted((c1.frame.deg(c1.min), c1.frame.deg(c1.max)))
    for end in ("pick", "place"):
        sel = [r for r in rows if r["end"] == end and r["ok"]]
        print(f"j1 at {end}: {nominal[(end, 'grip')]['j1_deg']:+.1f} deg nominal, {min(r['j1_deg'] for r in sel):+.1f}"
              f"..{max(r['j1_deg'] for r in sel):+.1f} over the offsets; travel {j1_lo:+.1f}..{j1_hi:+.1f}, "
              f"{min(r['j1_left_deg'] for r in sel):.1f} deg left")
    yawed = [r for r in rows if r["ok"] and r["yaw_deg"] != 0.0]
    j5_lo, j5_hi = sorted((c5.frame.deg(c5.min), c5.frame.deg(c5.max)))
    print(f"j5 at +-{cfg['offsets']['yaw_deg']:.0f} deg block yaw: {min(r['j5_deg'] for r in yawed):+.1f}.."
          f"{max(r['j5_deg'] for r in yawed):+.1f} deg against travel {j5_lo:+.1f}..{j5_hi:+.1f}, "
          f"{min(r['j5_left_deg'] for r in yawed):.1f} deg left")
    print("jaws at the grasp: "
          + (f"{jaws['rail_mm']:.1f} mm from rail {jaws['rail']}" if jaws["rail"]
             else f"no rail within {RAIL_REACH_MM:.0f} mm")
          + f" at worst ({jaws['end']}, along {jaws['along']:+.0f}, across {jaws['across']:+.0f}, yaw "
          f"{jaws['psi']:+.0f}); nearest other U part "
          + (f"{jaws['other_mm']:.1f} mm ({jaws['other']})" if jaws["other"]
             else f"more than {NEAR_REACH_MM:.0f} mm away"))
    print(f"swing ({sweep:.0f} deg of j1 toward the {side}): block bottom {swing['block'][0]:.1f} mm over "
          f"{swing['block'][1]}, arm {swing['arm'][0]:.1f} mm over {swing['arm'][1]}")
    moved = "kept" if desk["kept"] else "moved {:.0f} mm".format(desk["moved_mm"])
    if desk["moved_keeping_arm_yaw_mm"] is not None and not desk["kept"]:
        moved += " (keeping the arm's heading: {:.0f} mm)".format(desk["moved_keeping_arm_yaw_mm"])
    print(f"desk: m1 {moved}; arm pose (x, y, yaw, rise) = "
          f"({desk['x']:.3f}, {desk['y']:.3f}, {desk['arm_yaw_deg']:.2f}, {rise:.3f}) {desk['units']}; U top run "
          f"heads {desk['u_yaw_deg']:.2f} deg; {desk['inside_mm']:.1f} mm in from the nearest edge")
    print(f"legs: zone and trigger {'fit' if zone['on_straight'] else 'do NOT fit'} on the drive straight "
          f"({zone['trigger_mm'] + zone['block_half_mm']:.0f} of {zone['straight_mm']:.0f} mm); bolt features under "
          f"the base "
          f"({win[0]:.0f}..{win[1]:.0f} mm along): drive {bolts['drive']['in_window']}, idler "
          f"{bolts['idler']['in_window']}; length change "
          f"{'NOT needed' if zone['on_straight'] and cond2 else 'NEEDED'}")

    doc = {
        "_what": "Plan 1480's reach study, written by cad/ke50/u_cell.py. Regenerated on every run; never edit it "
                 "by hand. Millimetres and degrees unless named.",
        "inputs": {"stated": cfg, "motor_rpm": inp["rpm"], "drive_pitch_radius_mm": round(float(u["r_drive"]), 2),
                   "camera_fps": inp["camera_fps"], "firmware_rate_hz": inp["firmware_hz"], "rails": inp["rails"]},
        "stop": {k: (round(v, 4) if isinstance(v, float) else v) for k, v in zone.items()},
        "layout": {"legs_apart_mm": round(abs(lat), 2), "m1_to_pick_mm": round(radius, 2),
                   "place_from_idler_turn_mm": round(idler_end, 2)},
        "heading": {"side": side, "why": why,
                    "sides": {k: {"top_mm": round(v["top"], 1), "over": v["over"], "share": round(v["share"], 3),
                                  "swing_inside_table_mm": round(v["table"], 1)} for k, v in sides.items()}},
        "heights": {"chain_top_mm": round(chain_top, 2), "tip_depth_mm": round(d_tip, 2), "grip_site_mm": round(z_grip, 2),
                    "swing_top_mm": round(path_top, 2), "lift_block_bottom_mm": round(block_bottom, 2),
                    "lift_site_mm": round(z_lift, 2), "grasp_j6_tick": tick6, "grasp_gap_mm": round(gap6, 2)},
        "mount": {"m1_above_desk_mm": round(h, 1), "base_above_desk_mm": round(h - m1_plane, 1),
                  "m1_above_base_mm": round(m1_plane, 1), "worst_margin_mm": round(final["worst"], 1),
                  "base_heading_deg": round(wrap(-geo["phi"] - heading(u["travel"])), 4),
                  "_base_heading": "Which way the arm base's +x axis points in plan: degrees counter-clockwise "
                                   "from the top run's travel direction. The mount builds its foot to it.",
                  "scan": [[round(a, 1), round(w, 1)] for a, w in scan]},
        "margins": rows,
        "jaws": {k: (round(v, 2) if isinstance(v, float) else v) for k, v in jaws.items()},
        "swing": {"sweep_deg": round(sweep, 1),
                  "block_mm": round(swing["block"][0], 1), "block_over": swing["block"][1],
                  "arm_mm": round(swing["arm"][0], 1), "arm_over": swing["arm"][1]},
        "desk": {**{k: (round(v, 4) if isinstance(v, float) else v) for k, v in desk.items()},
                 "arm": {"x": round(desk["x"], 4), "y": round(desk["y"], 4), "yaw_deg": round(desk["arm_yaw_deg"], 4),
                         "rise": round(rise, 4)}},
        "legs": {"zone_on_straight": zone["on_straight"], "base_window_mm": [round(win[0], 1), round(win[1], 1)],
                 "bolt_features": bolts, "change_needed": not (zone["on_straight"] and cond2)},
    }
    OUT.write_text(json.dumps(finite(doc), indent=1, default=float) + "\n", encoding="utf-8")
    print(f"wrote {OUT.relative_to(REPO)} in {time.time() - t0:.0f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
