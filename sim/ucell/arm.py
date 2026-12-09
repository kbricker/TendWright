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
    if model.geom_bodyid[g]:
        return model.body(model.geom_bodyid[g]).name
    m = re.match(r"u_(\d+)", model.geom(g).name)
    if not m:
        return model.geom(g).name
    part = c["u"]["insts"][int(m.group(1))]["part"]
    return (KE.search(part) or [part])[0]


class Watch:
    # what the run did, read from the physics after each step: every contact the arm makes, and where the jaws were
    # at each of the bench's settle samples
    def __init__(self, c, jaws, every):
        model = c["model"]
        self.c, self.jaws, self.every, self.n, self.move = c, jaws, every, 0, ""
        self.arm = {g for g in range(model.ngeom) if model.body(model.geom_bodyid[g]).name.startswith("arm_")}
        self.touch, self.deep, self.poses = Counter(), {}, []

    def __call__(self):
        data = self.c["data"]
        for k in range(data.ncon):
            g1, g2 = int(data.contact.geom1[k]), int(data.contact.geom2[k])
            if g1 in self.arm or g2 in self.arm:
                key = (self.move, *sorted((who(self.c, g1), who(self.c, g2))))
                self.touch[key] += 1
                self.deep[key] = max(self.deep.get(key, 0.0), -float(data.contact.dist[k]) * 1000.0)
        self.n += 1
        if self.n % self.every == 0:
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


def move(c, line, twin, name, ticks, watch) -> dict:
    # one move to a joint pose, {joint: tick}: a clip from where the joints measure, played through the position
    # servos as the line steps. It ends when every joint has settled by the bench's own rule (hardware/bench/motion.py's
    # wait_settle): within its tolerance of the target and still, on consecutive samples, once the clip has played
    # out. It fails at the bench's deadline, the clip's duration and its grace. Never on time; nothing writes qpos
    from hardware.bench.motion import SAMPLE_S, SETTLE_GRACE_S, SETTLE_TOL_TICKS, STILL_SAMPLES, STILL_TICKS
    from sim.clip import DEFAULT_HZ, DEFAULT_PROFILE, Clip, Pose, clip_duration, sample_clip

    model, data = c["model"], c["data"]
    js = joints(c)
    prev = measured(c, twin, js)
    clip = Clip(name, [Pose("from", prev), Pose(name, ticks)], DEFAULT_PROFILE)
    frames, limit = sample_clip(clip), clip_duration(clip) + SETTLE_GRACE_S
    dt = model.opt.timestep
    hold, sample = max(1, round(1.0 / DEFAULT_HZ / dt)), max(1, round(SAMPLE_S / dt))
    still, n = 0, 0
    watch.move = name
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
                abs(now[i] - ticks[i]) <= SETTLE_TOL_TICKS and abs(now[i] - prev[i]) <= STILL_TICKS for i in js)
            still, prev = (still + 1 if done else 0), now
            if still >= STILL_SAMPLES:
                break
    now = measured(c, twin, js)
    return {"name": name, "ticks": ticks, "s": n * dt, "limit": limit, "settled": still >= STILL_SAMPLES,
            "err": max(abs(now[i] - ticks[i]) for i in js)}


def path(c, line, twin, moves, watch) -> list:
    return [move(c, line, twin, name, ticks, watch) for name, ticks in moves]


def plan(c) -> dict:
    # the cycle's moves with the jaws open, from home and back to it, as joint poses: over the block, down round it,
    # up, across on j1 to over the place, down, up and home. The block's pose is the scene's, all the moves know of
    # it; the place is the cell's, from the study, as the cycle's poses have it. At the pick the block sits centred
    # in the open jaws' gap, so the jaws clear both its faces; closing would push it across to the fixed jaw, the
    # pose the study takes, and the place is planned on that. Home lowers the shoulder to its rest first and then
    # folds: all at once, each joint on its own ramp, the elbow folds early and drives the gripper through the
    # shoulder's motor holder, the real meshes as well as the hulls
    from sim.ik import Solver
    from sim.twin import BASE_BODY, Twin

    twin = Twin()
    solver = Solver(twin)
    k = kin(c)
    model, data = k["model"], k["data"]
    s, u, w = c["s"], c["u"], c["w"]
    h = s["heights"]
    base = S.frame_of(data, model.body("arm_" + BASE_BODY).id)
    blk = S.frame_of(data, model.body("block").id)
    wide = opened(twin)
    t = w[:3, :3] @ np.r_[np.asarray(u["travel"], float), 0.0]
    place = (w @ np.r_[S.place_point(u, s), u["floor"], 1.0])[:3]
    g = grasp(k, twin, solver, base, blk)

    def at(p, z):
        return np.r_[p[:2], z]

    pick, face = blk[:3, 3], blk[:3, 0]
    rest = {i: cal.rest for i, cal in twin.cals.items()}
    out = {}
    for name, (q, f, off, seed) in (
            ("pre-grasp", (at(pick, h["lift_site_mm"]), face, g["off"], None)),
            ("grasp", (at(pick, h["grip_site_mm"]), face, g["off"], "pre-grasp")),
            ("lift", (at(pick, h["lift_site_mm"]), face, g["off"], "grasp")),
            ("swing", (at(place, h["lift_site_mm"]), -t, None, None)),
            ("place", (at(place, h["grip_site_mm"]), -t, None, "swing")),
            ("retreat", (at(place, h["lift_site_mm"]), -t, None, "place"))):
        out[name] = {**S.aim(c, solver, base, q, f, out.get(seed), off), 6: wide}
    out["lower"] = {**out["retreat"], 2: rest[2]}
    out["home"] = rest
    return {"twin": twin, "moves": list(out.items()), "rest": rest, **g}


def grasp(k, twin, solver, base, blk) -> dict:
    # At the study's grasp, the fixed jaw on the block's face and the moving jaw closed on it at the study's tick,
    # each jaw's pad: a box round the jaw's own mesh where it lies within the study's NEAR_MM of the block, its outer
    # face where the jaw meets the block. Then the jaws' gap across the block's height band as the moving jaw opens,
    # in the bench's settle tolerance: the widest it reaches before it lifts clear of the band, at which the block
    # sits centred. off is the grip site's offset from the block's centre that centres it
    from cad.ke50.u_cell import NEAR_MM
    from hardware.bench.motion import SETTLE_TOL_TICKS
    from sim.twin import TOOL_BODY, WRIST_BODY

    model, data = k["model"], k["data"]
    b, h = k["cfg"]["block_mm"], k["s"]["heights"]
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
    sign = np.sign(mid[ax])
    lo, hi = ends[WRIST_BODY]
    fixed = max(sign * lo[ax], sign * hi[ax])
    g = pads[TOOL_BODY]["geom"]
    pts = verts(g)
    other = [a for a in range(3) if a != ax]
    wide, gap, at = opened(twin), 0.0, None
    for tick in [*range(h["grasp_j6_tick"], wide, SETTLE_TOL_TICKS), wide]:
        put(k, twin, js, {**study, 6: tick})
        v = local(g, pts)
        band = v[(np.abs(v[:, other]) <= b / 2).all(axis=1)]
        if len(band) and sign * band[:, ax].min() - fixed > gap:
            gap, at = float((sign * band[:, ax]).min() - fixed), tick
    return {"pads": pads, "gap": gap, "gap_tick": at, "off": b / 2 + fixed + gap / 2, "study": study}


def sweep(c, p) -> tuple:
    # the arm's collision hulls along the plan as its clips play, posed at the bench's sample period: each hull's
    # bounds in the cell frame in mm over each period, a row a hull a period. A period's bounds hold the hull at both
    # its ends, so the straight path between; the arc strays from that by under a tenth of a mm at the arm's speeds
    from hardware.bench.motion import SAMPLE_S
    from sim.clip import DEFAULT_HZ, DEFAULT_PROFILE, Clip, Pose, sample_clip

    k = kin(c)
    mujoco, model, data = k["mj"], k["model"], k["data"]
    twin, js = p["twin"], joints(c)
    hulls = [g for g in range(model.ngeom) if model.geom_contype[g] and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
             and model.body(model.geom_bodyid[g]).name.startswith("arm_")]
    pts = []
    for g in hulls:
        i = model.geom_dataid[g]
        gr = model.mesh_graph[model.mesh_graphadr[i]:]
        nv = int(gr[0])
        pts.append(model.mesh_vert[model.mesh_vertadr[i] + gr[2 + nv:2 + 2 * nv]].astype(float))
    own = np.concatenate([np.full(len(v), n) for n, v in enumerate(pts)])
    cuts = np.r_[0, np.cumsum([len(v) for v in pts])[:-1]]
    pts = np.vstack(pts)
    every = max(1, round(SAMPLE_S * DEFAULT_HZ))
    lo, hi, was = [], [], None
    now = p["rest"]
    for name, ticks in p["moves"]:
        frames = sample_clip(Clip(name, [Pose("from", now), Pose(name, ticks)], DEFAULT_PROFILE))
        for f in frames[::every] + frames[-1:]:
            put(k, twin, js, f)
            q = data.geom_xpos[hulls][own] + np.einsum("nij,nj->ni", data.geom_xmat[hulls].reshape(-1, 3, 3)[own], pts)
            box = np.minimum.reduceat(q, cuts), np.maximum.reduceat(q, cuts)
            if was is not None:
                lo.append(np.minimum(box[0], was[0]))
                hi.append(np.maximum(box[1], was[1]))
            was = box
        now = ticks
    return np.vstack(lo) * 1000.0, np.vstack(hi) * 1000.0


def opened(twin) -> int:
    # the jaws open as wide as the model lets them: the calibration's open tick, or the model's limit short of it
    return twin.tick_of(6, twin.qpos_of(6, twin.cals[6].frame.open_tick)[0])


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
    # the arm through the plan's path with the jaws open, in physics, from home with the block at the pick: each move
    # settles in time, the arm touches nothing, and the jaws' least clearance to the rails and the study's nearest
    # other part, against the study's worst over its block offsets
    from cad.ke50.u_cell import RAIL_REACH_MM
    from hardware.bench.motion import SAMPLE_S, SETTLE_TOL_TICKS, STILL_SAMPLES, STILL_TICKS
    from sim.twin import TOOL_BODY, WRIST_BODY

    c = S.fresh(c)
    model, data, s, u, p = c["model"], c["data"], c["s"], c["u"], c["plan"]
    c["mj"].mj_forward(model, data)
    twin = p["twin"]
    watch = Watch(c, jaws(c), max(1, round(SAMPLE_S / model.opt.timestep)))
    moves = path(c, S.Line(c), twin, p["moves"], watch)
    times = ", ".join(f"{m['name']} {m['s']:.2f} s of {m['limit']:.2f}" + ("" if m["settled"] else " NOT SETTLED")
                      for m in moves)
    touch = {f"{k[1]}/{k[2]} at {k[0]}": f"{v} steps, {watch.deep[k]:.2f} mm deep" for k, v in watch.touch.items()}
    rails, other = set(s["inputs"]["rails"]), s["jaws"]["other"]
    code = [(KE.search(i["part"]) or [i["part"]])[0] for i in u["insts"]]
    near = {kind: [model.geom(f"u_{n}").id for n, k in enumerate(code) if want(k)]
            for kind, want in (("rail", rails.__contains__), ("other", other.__eq__))}
    rail = least(c, watch, near["rail"], RAIL_REACH_MM)
    side = least(c, watch, near["other"], RAIL_REACH_MM)
    j = s["jaws"]
    # each jaw's margin to the block at the grasp, open, as planned: posed by hand
    k = kin(c)
    put(k, twin, joints(c), dict(p["moves"])["grasp"])
    jaw = {body: next(g for g in jaws(c) if model.mesh(model.geom_dataid[g]).name == p["pads"][body]["mesh"])
           for body in (WRIST_BODY, TOOL_BODY)}
    fixed = S.apart(k, model.geom("block").id, jaw[WRIST_BODY], p["gap"])
    above = S.apart(k, model.geom("block").id, jaw[TOOL_BODY], RAIL_REACH_MM)
    b = c["cfg"]["block_mm"]

    def said(r):
        return f"{r[0]:.1f} mm ({r[2]} at {r[1]})" if r[1] else f"over {r[0]:.0f} mm"

    cal = twin.cals[6].frame.open_tick
    return [
        (f"moves, jaws open at tick {opened(twin)}, the model's widest (the calibration's open tick, {cal}, is "
         f"{twin.qpos_of(6, cal)[1]:.1f} deg past the model's range), line stepping, each done when its joints settle "
         f"by the bench's rule (within {SETTLE_TOL_TICKS} ticks, under {STILL_TICKS} ticks a {SAMPLE_S:g} s sample, "
         f"{STILL_SAMPLES} samples running) inside the clip's time and its grace: {times}; worst end error "
         f"{max(m['err'] for m in moves)} ticks", all(m["settled"] for m in moves)),
        (f"grasp centred in the jaws' gap at the block's height, {p['gap']:.1f} mm, the widest the moving jaw reaches "
         f"across the block's band as it opens (at tick {p['gap_tick']}; open, it rides {above:.1f} mm over the block): "
         f"the fixed jaw {fixed:.1f} mm off its face, the moving jaw coming down {p['gap'] - b - fixed:.1f} mm "
         f"beyond the far one", fixed > 0.0 and p["gap"] - b - fixed > 0.0),
        (f"over the path ({sum(m['s'] for m in moves):.1f} s) the arm touches {touch or 'nothing'}, the jaws by "
         f"their pads", not touch),
        (f"jaws over the path, the arm's own wrist and moving-jaw meshes against the kit's, measured as scene.apart "
         f"measures at the {NEAREST} nearest of {len(watch.poses)} recorded poses: rails {said(rail)} against the "
         f"study's {j['rail_mm']} ({j['rail']}); {other} {said(side)} against its {j['other_mm']}",
         rail[0] >= j["rail_mm"] and side[0] >= j["other_mm"]),
    ]
