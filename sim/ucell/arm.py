import math
import re
import sys
import types
from collections import Counter
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from cad.ke50 import u_desk as U  # noqa: E402
from sim.ucell import scene as S  # noqa: E402

KE = re.compile(r"KE-\d{4}")
NEAREST = 3  # the recorded poses, screened nearest by vertices, that the jaws' clearance is measured at in full
SCREEN = 4096  # about how many points of each mesh the screening takes, in space order
# the moves the block hangs in the jaws through, over which its slip in them is measured
CARRY = ("lift", "square", "swing")
AWAY = ("swing", "place", "retreat")  # the moves at the place, the same whatever the block's pose at the pick


def joints(c) -> dict:
    # each servo's joint id against its qpos address and its actuator
    from sim.twin import JOINT_MAPS

    model = c["model"]
    return {i: (int(model.jnt_qposadr[model.joint(f"arm_{m.model_joint}").id]),
                int(model.actuator(f"arm_{m.model_joint}").id)) for i, m in JOINT_MAPS.items()}


def measured(c, twin, js) -> dict:
    return {i: twin.tick_of(i, float(c["data"].qpos[a])) for i, (a, _) in js.items()}


def who(c, g) -> str:
    model = c["model"]
    name = model.geom(g).name
    if name.startswith("pad_"):
        return name
    if model.geom_bodyid[g]:
        return model.body(model.geom_bodyid[g]).name
    m = re.match(r"u_(\d+)", name)
    if not m:
        return name
    part = c["u"]["insts"][int(m.group(1))]["part"]
    return (KE.search(part) or [part])[0]


class Watch:
    # what the run did, read from the physics after each step: every contact the arm makes, and the block's other
    # than on the chain; where the jaws were at each of the bench's settle samples; the block's frame and the wrist's
    # as each move starts, and the pads' squeeze as the block is lifted; and how far the block slips in the jaws
    # while it hangs in them
    def __init__(self, c, jaws, every):
        from sim.twin import WRIST_BODY

        model = c["model"]
        self.c, self.jaws, self.every, self.n, self.move = c, jaws, every, 0, ""
        self.arm = {g for g in range(model.ngeom) if model.body(model.geom_bodyid[g]).name.startswith("arm_")}
        self.blk, self.under = model.geom("block").id, {model.geom(n).id for n in c["surfaces"]}
        self.pads = {g for g in self.arm if model.geom(g).name.startswith("pad_")}
        self.body, self.wrist = model.body("block").id, model.body("arm_" + WRIST_BODY).id
        self.touch, self.deep, self.poses, self.at = Counter(), {}, [], {}
        self.slip, self.ref, self.squeeze = 0.0, None, {}

    def begin(self, name):
        mujoco, model, data = self.c["mj"], self.c["model"], self.c["data"]
        self.move = name
        self.at[name] = S.frame_of(data, self.body), S.frame_of(data, self.wrist)
        if name != CARRY[0]:
            return
        self.ref = np.linalg.inv(self.at[name][1]) @ self.at[name][0]
        f = np.zeros(6)
        for k in range(data.ncon):
            g1, g2 = int(data.contact.geom1[k]), int(data.contact.geom2[k])
            if self.blk in (g1, g2) and g1 + g2 - self.blk in self.pads:
                mujoco.mj_contactForce(model, data, k, f)
                name = who(self.c, g1 + g2 - self.blk)
                self.squeeze[name] = self.squeeze.get(name, 0.0) + float(f[0])

    def __call__(self):
        data = self.c["data"]
        for k in range(data.ncon):
            g1, g2 = int(data.contact.geom1[k]), int(data.contact.geom2[k])
            if g1 in self.arm or g2 in self.arm or (self.blk in (g1, g2) and g1 + g2 - self.blk not in self.under):
                key = (self.move, *sorted((who(self.c, g1), who(self.c, g2))))
                self.touch[key] += 1
                self.deep[key] = max(self.deep.get(key, 0.0), -float(data.contact.dist[k]) * 1000.0)
        if self.move in CARRY:
            rel = np.linalg.inv(S.frame_of(data, self.wrist)) @ S.frame_of(data, self.body)
            self.slip = max(self.slip, float(np.linalg.norm(rel[:3, 3] - self.ref[:3, 3])))
        self.n += 1
        if self.jaws and self.n % self.every == 0:
            self.poses.append((self.move, data.geom_xpos[self.jaws].copy(), data.geom_xmat[self.jaws].copy()))


def kin(c) -> dict:
    # a copy of the scene's state to pose by hand: nothing here steps the physics
    mujoco, model = c["mj"], c["model"]
    data = mujoco.MjData(model)
    data.qpos[:] = c["data"].qpos
    mujoco.mj_kinematics(model, data)
    return {**c, "data": data}


def put(k, twin, js, ticks) -> None:
    for i, (a, _) in js.items():
        k["data"].qpos[a] = twin.qpos_of(i, ticks[i])[0]
    k["mj"].mj_kinematics(k["model"], k["data"])


def move(c, line, twin, name, ticks, watch, jaw=None) -> dict:
    # one move to a joint pose, {joint: tick}: a clip from where the joints measure, played through the position
    # servos as the line steps. It ends when every joint has settled by the bench's own rule (hardware/bench/motion.py's
    # wait_settle): within its tolerance of the target and still, on consecutive samples, once the clip has played
    # out. It fails at the bench's deadline, the clip's duration and its grace. Never on time; nothing writes qpos.
    # The jaw is told to close, jaw "close", or held closed, "hold", without a target it can reach: its servo closes
    # it on whatever is between the pads and it stops there, so it settles by stillness alone, where it stops. Held,
    # its servo is told the target from the move's start, never where the jaw measures, so the squeeze never lets up
    from hardware.bench.motion import SAMPLE_S, SETTLE_GRACE_S, SETTLE_TOL_TICKS, STILL_SAMPLES, STILL_TICKS
    from sim.clip import DEFAULT_HZ, DEFAULT_PROFILE, Clip, Pose, clip_duration, sample_clip

    model, data = c["model"], c["data"]
    js = joints(c)
    prev = measured(c, twin, js)
    free = {6} if jaw else set()
    clip = Clip(name, [Pose("from", {**prev, 6: ticks[6]} if jaw == "hold" else prev), Pose(name, ticks)],
                DEFAULT_PROFILE)
    frames, limit = sample_clip(clip), clip_duration(clip) + SETTLE_GRACE_S
    dt = model.opt.timestep
    hold, sample = max(1, round(1.0 / DEFAULT_HZ / dt)), max(1, round(SAMPLE_S / dt))
    still, n = 0, 0
    watch.begin(name)
    while n * dt < limit:
        f = frames[min(n // hold, len(frames) - 1)]
        for i, (_, a) in js.items():
            data.ctrl[a] = twin.qpos_of(i, f[i])[0]
        S.step(c, line)
        watch()
        n += 1
        if n % sample == 0:
            now = measured(c, twin, js)
            done = n // hold >= len(frames) - 1 and all(
                (i in free or abs(now[i] - ticks[i]) <= SETTLE_TOL_TICKS) and abs(now[i] - prev[i]) <= STILL_TICKS
                for i in js)
            still, prev = (still + 1 if done else 0), now
            if still >= STILL_SAMPLES:
                break
    now = measured(c, twin, js)
    return {"name": name, "ticks": ticks, "s": n * dt, "limit": limit, "settled": still >= STILL_SAMPLES,
            "err": max(abs(now[i] - ticks[i]) for i in js if i not in free), "jaw": now[6]}


def holding(twin, tick) -> bool:
    # the held signal for the cell's logic, from the jaw's settled tick once its servo has closed it: it stops at the
    # block's width when it holds the block and closes fully when it does not. Held is settled short of fully closed
    # by more than the bench's settle tolerance
    from hardware.bench.motion import SETTLE_TOL_TICKS

    return abs(tick - closed(twin)) > SETTLE_TOL_TICKS


def run(c, p, blk, upto=None, record=False) -> dict:
    # the plan in physics on state of its own, the line stopped: the arm from home, the block at rest at blk, a frame
    # in the cell in mm, through the moves up to upto; the jaws' poses recorded only if asked
    from hardware.bench.motion import SAMPLE_S

    c = S.fresh(c)
    model, twin = c["model"], p["twin"]
    S.stage(c, twin, p["rest"], blk)
    watch = Watch(c, jaws(c) if record else [], max(1, round(SAMPLE_S / model.opt.timestep)))
    line, done = S.Line(c), {}
    for name, ticks in p["moves"]:
        done[name] = move(c, line, twin, name, ticks, watch, p["jaw"].get(name))
        if name == upto:
            break
    return {"c": c, "watch": watch, "moves": done}


def poses(c, station=None) -> list:
    # the block at rest on the chain at a path station, by default the pick, square to it, and at each corner of the
    # validator's offsets: moved along and across the chain and turned about its own vertical. Each a frame in the
    # cell, in mm
    u, w, s, cfg = c["u"], c["w"], c["s"], c["cfg"]
    o, b = cfg["offsets"], cfg["block_mm"]
    xy, along = U.at(u["segs"], s["stop"]["pick_mm"] if station is None else station)
    left = np.array([-along[1], along[0]])
    out = [("centre", 0.0, 0.0, 0.0)] + [
        (f"{a:+g} mm along, {x:+g} across, {y:+g} deg", a, x, y) for a in (-o["along_mm"], o["along_mm"])
        for x in (-o["across_mm"], o["across_mm"]) for y in (-o["yaw_deg"], o["yaw_deg"])]
    return [(name, w @ U.shift(*(xy + a * along + x * left), u["chain_top"] + b / 2) @ U.rot_z(S.heading(-along) + y))
            for name, a, x, y in out]


def plans(c) -> list:
    # the cycle planned for each of poses(c), the block's true pose handed in; the jaws' pads and the grasp's offset
    # are the arm's own, found once, at the pick, and the moves from the swing on are the same for every pose
    from sim.ik import Solver
    from sim.twin import BASE_BODY, Twin

    twin = Twin()
    solver = Solver(twin)
    k = kin(c)
    base = S.frame_of(k["data"], k["model"].body("arm_" + BASE_BODY).id)
    at = poses(c)
    g = grasp(k, twin, solver, base, at[0][1])
    first = plan(c, twin, solver, base, at[0][1], g)
    return [(at[0][0], at[0][1], first)] + [(name, blk, plan(c, twin, solver, base, blk, g, first))
                                            for name, blk in at[1:]]


def plan(c, twin, solver, base, blk, g, same=None) -> dict:
    # The cycle's moves for a block at blk, a frame in the cell in mm, as joint poses: from home over the block with
    # the jaws open, down round it with the fixed jaw the layout's margin off its near face, the jaw's servo closing
    # on it (which pushes it the margin across to the fixed jaw), up, the wrist rolling it square to the chain there,
    # the jaws closing along its travel, across on j1 to over the place point, down to set it on the chain there, the
    # jaws open, up, and home. The swing and the place keep the square yaw, so the block is set down square. At the
    # place the block sits in the jaws as the study's grasp has it, against the fixed jaw, so the grip site goes the
    # study's offset from the place point. Home lowers the shoulder to its rest first and then folds: all at once,
    # each joint on its own ramp, the elbow folds early and drives the gripper through the shoulder's motor holder,
    # the real meshes as well as the hulls. The moves at the place are taken from same, a plan for another pose, when
    # given
    s, u, w = c["s"], c["u"], c["w"]
    h = s["heights"]
    wide, shut = opened(twin), closed(twin)
    t = w[:3, :3] @ np.r_[np.asarray(u["travel"], float), 0.0]
    place = (w @ np.r_[S.place_point(u, s), u["chain_top"] + c["cfg"]["block_mm"] / 2, 1.0])[:3]

    def at(p, z):
        return np.r_[p[:2], z]

    pick, face = blk[:3, 3], blk[:3, 0]
    rest = {i: cal.rest for i, cal in twin.cals.items()}
    out = {n: t for n, t in same["moves"] if n in AWAY} if same else {}
    for name, (q, f, off, seed, j6) in (
            ("pre-grasp", (at(pick, h["lift_site_mm"]), face, g["off"], None, wide)),
            ("grasp", (at(pick, h["grip_site_mm"]), face, g["off"], "pre-grasp", wide)),
            ("lift", (at(pick, h["lift_site_mm"]), face, g["off"], "grasp", shut)),
            ("square", (at(pick, h["lift_site_mm"]), t, g["off"], "lift", shut)),
            ("swing", (at(place, h["lift_site_mm"]), -t, None, None, shut)),
            ("place", (at(place, h["grip_site_mm"]), -t, None, "swing", shut)),
            ("retreat", (at(place, h["lift_site_mm"]), -t, None, "place", wide))):
        if name not in out:
            out[name] = {**S.aim(c, solver, base, q, f, out.get(seed), off), 6: j6}
    moves = [("pre-grasp", out["pre-grasp"]), ("grasp", out["grasp"]), ("close", {**out["grasp"], 6: shut}),
             ("lift", out["lift"]), ("square", out["square"]), ("swing", out["swing"]), ("place", out["place"]),
             ("open", {**out["place"], 6: wide}), ("retreat", out["retreat"]),
             ("lower", {**out["retreat"], 2: rest[2]}), ("home", rest)]
    return {"twin": twin, "moves": moves,
            "jaw": {"close": "close", **{n: "hold" for n in ("lift", "square", "swing", "place")}},
            "rest": rest, "blk": blk, "place": place, **g}


def grasp(k, twin, solver, base, blk) -> dict:
    # At the study's grasp, the fixed jaw on the block's face and the moving jaw closed on it at the study's tick,
    # each jaw's pad: a box round the jaw's own mesh where it lies within the study's NEAR_MM of the block, its outer
    # face where the jaw meets the block. off is the grip site's offset from the block's centre, toward the fixed jaw,
    # that puts the fixed jaw the layout's margin off the block's near face. Then the jaws' gap across the block's
    # height band as the moving jaw opens, in the bench's settle tolerance: the widest it reaches before it lifts
    # clear of the band, where the closing jaw comes down beside the block
    from cad.ke50.u_cell import NEAR_MM
    from hardware.bench.motion import SETTLE_TOL_TICKS
    from sim.twin import TOOL_BODY, WRIST_BODY

    model, data = k["model"], k["data"]
    b, h, margin = k["cfg"]["block_mm"], k["s"]["heights"], k["cfg"]["block"]["jaw_margin_mm"]
    js = joints(k)
    study = {**S.aim(k, solver, base, np.r_[blk[:2, 3], h["grip_site_mm"]], blk[:3, 0]), 6: h["grasp_j6_tick"]}
    put(k, twin, js, study)
    R, o = blk[:3, :3], blk[:3, 3]

    def local(g, v):
        return ((data.geom_xpos[g] + v @ data.geom_xmat[g].reshape(3, 3).T) * 1000.0 - o) @ R

    def verts(g):
        i = model.geom_dataid[g]
        return model.mesh_vert[model.mesh_vertadr[i]:model.mesh_vertadr[i] + model.mesh_vertnum[i]].astype(float)

    def gap_to(v):
        q = np.abs(v) - b / 2
        return np.linalg.norm(np.maximum(q, 0.0), axis=1) + np.minimum(q.max(axis=1), 0.0)

    pads, ends = {}, {}
    for body in (WRIST_BODY, TOOL_BODY):
        bid = model.body("arm_" + body).id
        g = min((gap_to(local(g, verts(g))).min(), g) for g in jaws(k) if model.geom_bodyid[g] == bid)[1]
        v = local(g, verts(g))
        near = v[gap_to(v) < NEAR_MM]
        lo, hi = near.min(axis=0), near.max(axis=0)
        rel = np.linalg.inv(S.frame_of(data, bid)) @ blk @ U.shift(*((lo + hi) / 2))
        pads[body] = {"geom": g, "mesh": model.mesh(model.geom_dataid[g]).name, "t": rel, "half": (hi - lo) / 2}
        ends[body] = (lo, hi)
    # the axis the jaws close along, in the block's frame, and x along it from the fixed jaw toward the moving one
    mid = sum(ends[TOOL_BODY]) / 2
    ax = int(np.abs(mid).argmax())
    sign = float(np.sign(mid[ax]))
    lo, hi = ends[WRIST_BODY]
    fixed = max(sign * lo[ax], sign * hi[ax])
    g = pads[TOOL_BODY]["geom"]
    pts = verts(g)
    other = [a for a in range(3) if a != ax]
    wide, gap, at = opened(twin), 0.0, None
    for tick in [*range(h["grasp_j6_tick"], wide, SETTLE_TOL_TICKS), wide]:
        put(k, twin, js, {**study, 6: tick})
        v = local(g, pts)
        band = sign * v[(np.abs(v[:, other]) <= b / 2).all(axis=1), ax]
        if len(band) and band.min() - fixed > gap:
            gap, at = float(band.min() - fixed), tick
    return {"pads": pads, "gap": gap, "gap_tick": at, "off": b + margin + fixed, "ax": ax, "sign": sign,
            "study": study}


def sweep(c, plans) -> tuple:
    # the arm's collision hulls along each plan as its clips play, posed at the bench's sample period: each hull's
    # bounds in the cell frame in mm over each period, a row a hull a period. A period's bounds hold the hull at both
    # its ends, so the straight path between; the arc strays from that by under a tenth of a mm at the arm's speeds.
    # Closed on the block, the jaw stops at the block's width, the study's grasp tick, wherever its servo is told to
    # go. The first plan is swept whole, the rest to the swing's end, from where they are all the same. The block in
    # the jaws adds no part: it is lifted over the U by the study's clearance, and at the pick and the place it rests
    # on the chain where it stands
    from hardware.bench.motion import SAMPLE_S
    from sim.clip import DEFAULT_HZ, DEFAULT_PROFILE, Clip, Pose, sample_clip

    k = kin(c)
    mujoco, model, data = k["mj"], k["model"], k["data"]
    js = joints(c)
    hulls = [g for g in range(model.ngeom) if model.geom_contype[g] and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
             and model.body(model.geom_bodyid[g]).name.startswith("arm_")]
    pts = []
    for g in hulls:
        i = model.geom_dataid[g]
        gr = model.mesh_graph[model.mesh_graphadr[i]:]
        nv = int(gr[0])
        pts.append(model.mesh_vert[model.mesh_vertadr[i] + gr[2 + nv:2 + 2 * nv]].astype(float))
    hold = c["s"]["heights"]["grasp_j6_tick"]
    every = max(1, round(SAMPLE_S * DEFAULT_HZ))
    lo, hi = [], []
    for k_, (_, _, p) in enumerate(plans):
        twin, wide = p["twin"], opened(p["twin"])
        was, now = None, p["rest"]
        names = [n for n, _ in p["moves"]]
        for name, ticks in p["moves"][:None if not k_ else names.index(AWAY[0]) + 1]:
            grip = name in p["jaw"]
            for f in (lambda fr: fr[::every] + fr[-1:])(
                    sample_clip(Clip(name, [Pose("from", now), Pose(name, ticks)], DEFAULT_PROFILE))):
                if grip and (f[6] - hold) * (wide - hold) < 0:
                    f = {**f, 6: hold}
                put(k, twin, js, f)
                q = [v @ m.reshape(3, 3).T + x for v, m, x in zip(pts, data.geom_xmat[hulls], data.geom_xpos[hulls])]
                box = np.array([v.min(axis=0) for v in q]), np.array([v.max(axis=0) for v in q])
                if was is not None:
                    lo.append(np.minimum(box[0], was[0]))
                    hi.append(np.maximum(box[1], was[1]))
                was = box
            now = {**ticks, 6: hold} if grip else ticks
    return np.vstack(lo) * 1000.0, np.vstack(hi) * 1000.0


def opened(twin) -> int:
    # the jaws open as wide as the model lets them: the calibration's open tick, or the model's limit short of it
    return twin.tick_of(6, twin.qpos_of(6, twin.cals[6].frame.open_tick)[0])


def closed(twin) -> int:
    # the jaws' servo told to close: the calibration's closed tick, or the model's limit short of it
    return twin.tick_of(6, twin.qpos_of(6, twin.cals[6].frame.closed_tick)[0])


def jaws(c) -> list:
    # the jaws as the study measures them: the arm's own meshes on the wrist and the moving jaw, not the cell's camera
    from sim.twin import TOOL_BODY, WRIST_BODY

    mujoco, model = c["mj"], c["model"]
    bodies = {model.body("arm_" + n).id for n in (WRIST_BODY, TOOL_BODY)}
    return S.solids(c, [g for g in range(model.ngeom) if model.geom_bodyid[g] in bodies
                        and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and model.geom_contype[g] == 0
                        and model.mesh(model.geom_dataid[g]).name.startswith("arm_")])


def least(c, watch, parts, cap) -> tuple:
    # mm from the jaws to the nearest of parts over the run, and the move it was at: each recorded pose screened by
    # the meshes' vertices, then the NEAREST of them measured in full as scene.apart measures, on points STEP_MM apart
    model, data = c["model"], c["data"]
    local = [model.mesh_vert[model.mesh_vertadr[model.geom_dataid[g]]:][:model.mesh_vertnum[model.geom_dataid[g]]]
             .astype(float) for g in watch.jaws]
    local = [v[::max(1, len(v) // SCREEN)] for v in local]
    box = {n: (t.min(axis=(0, 1)), t.max(axis=(0, 1))) for n in parts for t in [S.triangles(c, n)]}
    fixed, screened = {}, []
    for k, (_, xpos, xmat) in enumerate(watch.poses):
        p = np.vstack([x + v @ r.reshape(3, 3).T for x, r, v in zip(xpos, xmat, local)])
        lo, hi = p.min(axis=0), p.max(axis=0)
        close = [n for n, (a, b) in box.items()
                 if np.linalg.norm(np.maximum(0.0, np.maximum(a - hi, lo - b))) * 1000.0 < cap]
        if not close:
            continue
        for n in close:
            if n not in fixed:
                f = S.fine(S.triangles(c, n))
                fixed[n] = f[::max(1, len(f) // SCREEN)]
        p = S.order(p)
        d, n = min((S.closest(p, fixed[n], cap / 1000.0), n) for n in close)
        screened.append((d, k, n))
    view = types.SimpleNamespace(geom_xpos=data.geom_xpos.copy(), geom_xmat=data.geom_xmat.copy())
    best = (cap, None, None)
    for _, k, n in sorted(screened)[:NEAREST]:
        name, xpos, xmat = watch.poses[k]
        view.geom_xpos[watch.jaws], view.geom_xmat[watch.jaws] = xpos, xmat
        d = min(S.apart({**c, "data": view}, g, n, best[0]) for g in watch.jaws)
        if d < best[0]:
            best = (d, name, who(c, n))
    return best


def checks(c) -> list:
    # the cycle in physics, block in hand, from home with the block at rest at the pick and at each of the validator's
    # corners, each planned on the block's true pose: each move settles in time; on the way down the fixed jaw is the
    # margin off the block; the jaw's servo closes on it, pushing it, and stops at its width, the held signal; the
    # block's slip in the jaws over the lift and swing; where it is set down; what the arm and the block touch; with
    # no block at the pick, the jaw closes fully, not held; and over the run at the pick, the jaws' least clearance
    # to the rails and the study's nearest other part, against the study's worst over its block offsets
    from cad.ke50.u_cell import NEAR_MM, RAIL_REACH_MM
    from hardware.bench.motion import SAMPLE_S, SETTLE_TOL_TICKS, STILL_SAMPLES, STILL_TICKS
    from sim.twin import TOOL_BODY, WRIST_BODY

    model, s, u, cfg = c["model"], c["s"], c["u"], c["cfg"]
    b, bc = cfg["block_mm"], cfg["block"]
    margin = bc["jaw_margin_mm"]
    _, blk0, p = c["plans"][0]
    twin = p["twin"]
    lid, body = model.geom("block").id, model.body("block").id
    under = {model.geom(n).id for n in c["surfaces"]}
    runs = []
    for k, (name, blk, q) in enumerate(c["plans"]):
        r = run(c, q, blk, record=not k)
        d, w = r["c"]["data"], r["watch"]
        end = S.frame_of(d, body)
        r.update(name=name, push=float(np.linalg.norm(w.at[CARRY[0]][0][:3, 3] - w.at["close"][0][:3, 3])),
                 off=float(np.linalg.norm(end[:2, 3] - q["place"][:2])),
                 tilt=math.degrees(math.acos(min(1.0, float(end[2, 2])))), jaw=r["moves"]["close"]["jaw"], slip=w.slip,
                 on=sum(1 for g1, g2 in zip(d.contact.geom1, d.contact.geom2)
                        if lid in (g1, g2) and g1 + g2 - lid in under))
        runs.append(r)
    gone = blk0.copy()
    gone[:3, 3] = p["place"]
    miss = run(c, p, gone, upto="close")["moves"]
    first = runs[0]
    times = ", ".join(f"{m['name']} {m['s']:.2f} s of {m['limit']:.2f}" for m in first["moves"].values())
    late = [f"{m['name']} at {r['name']}" for r in runs for m in r["moves"].values() if not m["settled"]]
    pads = {f"pad_{n}" for n in (WRIST_BODY, TOOL_BODY)}
    good, bad = Counter(), {}
    for r in runs:
        for key, n in r["watch"].touch.items():
            if key[1] == "block" and key[2] in pads:
                good[key[2]] += n
            else:
                bad[f"{key[1]}/{key[2]} at {key[0]}, {r['name']}"] = f"{n} steps, {r['watch'].deep[key]:.2f} mm deep"
    rails, other = set(s["inputs"]["rails"]), s["jaws"]["other"]
    code = [(KE.search(i["part"]) or [i["part"]])[0] for i in u["insts"]]
    near = {kind: [model.geom(f"u_{n}").id for n, k in enumerate(code) if want(k)]
            for kind, want in (("rail", rails.__contains__), ("other", other.__eq__))}
    rail = least(first["c"], first["watch"], near["rail"], RAIL_REACH_MM)
    side = least(first["c"], first["watch"], near["other"], RAIL_REACH_MM)
    j = s["jaws"]
    # each jaw's clearance to the block on the way down, open, as planned: posed by hand at the grasp
    k = kin(c)
    put(k, twin, joints(c), dict(p["moves"])["grasp"])
    jaw = {n: next(g for g in jaws(c) if model.mesh(model.geom_dataid[g]).name == p["pads"][n]["mesh"])
           for n in (WRIST_BODY, TOOL_BODY)}
    fixed = S.apart(k, lid, jaw[WRIST_BODY], RAIL_REACH_MM)
    above = S.apart(k, lid, jaw[TOOL_BODY], RAIL_REACH_MM)

    def said(r):
        return f"{r[0]:.1f} mm ({r[2]} at {r[1]})" if r[1] else f"over {r[0]:.0f} mm"

    def span(key, f):
        v = [r[key] for r in runs]
        return f"{min(v):{f}} to {max(v):{f}}"

    cal, shut, wide = twin.cals[6].frame.open_tick, closed(twin), opened(twin)
    force = float(model.actuator_forcerange[joints(c)[6][1], 1])
    pushes = [r["push"] for r in runs]
    return [
        (f"the cycle, block in hand, planned on its true pose, at the pick and at its {len(runs) - 1} corners "
         f"({cfg['offsets']['along_mm']:g} mm along and across, {cfg['offsets']['yaw_deg']:g} deg): every move settles "
         f"by the bench's rule (within {SETTLE_TOL_TICKS} ticks, under {STILL_TICKS} ticks a {SAMPLE_S:g} s sample, "
         f"{STILL_SAMPLES} samples running) inside the clip's time and its grace, the jaw by stopping still where its "
         f"servo closes it; at the pick {times}; worst end error {max(m['err'] for r in runs for m in r['moves'].values())}"
         f" ticks" + (f"; NOT SETTLED: {', '.join(late)}" if late else ""), not late),
        (f"on the way down, jaws open at tick {wide}, the model's widest (the calibration's open tick, {cal}, is "
         f"{twin.qpos_of(6, cal)[1]:.1f} deg past its range): the fixed jaw {fixed:.1f} mm off the block's near face "
         f"(the layout's margin, {margin:g} mm), the moving jaw {above:.1f} mm over the block; closing, it comes into "
         f"the block's height band {p['gap']:.1f} mm from the fixed jaw (tick {p['gap_tick']}), "
         f"{p['gap'] - margin - b:.1f} mm beyond the far face", fixed > 0.0 and p["gap"] - margin - b > 0.0),
        (f"the jaw closes by its servo, the model's {force:.2f} N m, no weld, on pads at friction {bc['jaw_friction']} "
         f"(the layout's), the block {c['block']['grams']:.2f} g of {c['block']['material']}: it pushes the block "
         f"{span('push', '.2f')} mm across to the fixed jaw (the margin, {margin:g} mm, to within {NEAR_MM:g}) and stops "
         f"at tick {span('jaw', 'd')}, the block's width (the study's grasp is tick {s['heights']['grasp_j6_tick']}, "
         f"fully closed {shut}): held at every pose, by the held signal (stopped more than {SETTLE_TOL_TICKS} ticks "
         f"short of fully closed); at the pick the pads squeeze "
         + ", ".join(f"{v:.1f} N" for v in first["watch"].squeeze.values()),
         all(holding(twin, r["jaw"]) for r in runs) and max(abs(v - margin) for v in pushes) <= NEAR_MM),
        (f"the grasp holds: the block slips {span('slip', '.2f')} mm in the jaws over the "
         f"{', '.join(CARRY[:-1])} and {CARRY[-1]}, MuJoCo's soft friction creeping, against the place's "
         f"{bc['place_mm']:g} mm",
         max(r["slip"] for r in runs) <= bc["place_mm"]),
        (f"set down on the idler leg's chain at the place point: {span('off', '.2f')} mm off it and "
         f"{span('tilt', '.2f')} deg off upright (limits {bc['place_mm']:g}, {bc['place_deg']:g}), resting on the "
         f"chain: {'at every pose' if all(r['on'] for r in runs) else 'NOT at ' + ', '.join(r['name'] for r in runs if not r['on'])}",
         all(r["off"] <= bc["place_mm"] and r["tilt"] <= bc["place_deg"] and r["on"] for r in runs)),
        (f"over the runs ({sum(m['s'] for m in first['moves'].values()):.1f} s at the pick) the arm touches only the "
         f"block, by its pads ({', '.join(f'{n} {v} steps' for n, v in sorted(good.items()))}), and the block "
         f"nothing but them and the chain" + (f"; ALSO {bad}" if bad else ""), not bad and len(good) == 2),
        (f"a miss, no block at the pick (it rests away at the place point): the jaw closes to tick {miss['close']['jaw']} "
         f"(fully closed {shut}), {'held' if holding(twin, miss['close']['jaw']) else 'not held'}",
         miss["close"]["settled"] and not holding(twin, miss["close"]["jaw"])),
        (f"jaws over the run at the pick, the arm's own wrist and moving-jaw meshes against the kit's, measured as "
         f"scene.apart measures at the {NEAREST} nearest of {len(first['watch'].poses)} recorded poses: rails "
         f"{said(rail)} against the study's {j['rail_mm']} ({j['rail']}); {other} {said(side)} against its "
         f"{j['other_mm']}", rail[0] >= j["rail_mm"] and side[0] >= j["other_mm"]),
    ]
