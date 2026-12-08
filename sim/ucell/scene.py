import itertools
import json
import math
import re
import sys
import time
from collections import Counter
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from cad.ke50 import u_desk as U  # noqa: E402

MOUNT = REPO / "cad" / "ke50" / "mount"
PLACEMENT = MOUNT / "placement.json"
CAMERAS = REPO / "cameras.json"
# The arm can fold down beside its own base, onto the top block and the tube under it, so those two collide; the
# tower does as its convex hull, foot and all. The bars and plates stay at or below 16 mm, 195 mm under the jaw tips
# at the chain (cad/ke50/mount/README.md), where neither the arm nor the block reaches, so they are drawn only.
COLLIDE = ("tower", "top_block")
STILL = "u_cell_overview.png"
# the selftest's run and its limits, set by plan 1480
SETTLE_S = 2.0
MOVE_MM = 0.5
TILT_DEG = 1.0
BASE_MM = 0.1
BASE_DEG = 0.05
FRAME_S = 1 / 30  # the viewer's refresh while it shows the static scene
STEP_MM = 0.5  # the surface spacing the camera clearances are measured on: each is good to about this
BLOCK = 256  # points the clearance takes at a time


def heading(v) -> float:
    return math.degrees(math.atan2(v[1], v[0]))


def pose(mujoco, t) -> dict:
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(t[:3, :3], dtype=float).reshape(9))
    return {"pos": t[:3, 3] / 1000.0, "quat": q}


def surfaces(spec, mujoco, u, w, pitch, group) -> list:
    # The top run's carrying surface, static for now. Each piece's body sits where its joint goes later: a
    # straight's x axis along the way the chain carries on it, for a slide, and a bend's origin on its pivot, for a
    # hinge. A bend is one convex piece per chain pitch, as rigid as the links that ride it.
    lo, hi = u["link"]["lo"], u["link"]["hi"]
    top, depth = u["chain_top"], hi[2] - lo[2]
    names, count = [], Counter()
    for seg in u["segs"]:
        kind = "straight" if seg[0] == "line" else "bend"
        count[kind] += 1
        name = f"surface_{kind}_{count[kind]}"
        if kind == "straight":
            p0, p1 = np.asarray(seg[1], float), np.asarray(seg[2], float)
            length = float(np.linalg.norm(p1 - p0))
            carry = (p0 - p1) / length  # the path runs from the drive; the top run carries toward it
            mid = (p0 + p1) / 2
            body = spec.worldbody.add_body(name=name, **pose(mujoco, w @ U.shift(mid[0], mid[1], top)
                                                             @ U.rot_z(heading(carry))))
            body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX,
                          size=[length / 2000.0, (hi[1] - lo[1]) / 2000.0, depth / 2000.0],
                          pos=[0.0, (hi[1] + lo[1]) / 2000.0, -depth / 2000.0], group=group)
            names.append(name)
            continue
        _, c, r, a0, a1 = seg
        # a link's left side, seen along the way it is carried, lies outward of the path where the path turns left
        sgn = math.copysign(1.0, a1 - a0)
        r_in, r_out = sorted((r + sgn * lo[1], r + sgn * hi[1]))
        pieces = max(1, math.ceil(r * abs(a1 - a0) / pitch))
        body = spec.worldbody.add_body(name=name, **pose(mujoco, w @ U.shift(c[0], c[1], top)))
        for k in range(pieces):
            arc = [a0 + (a1 - a0) * (k + j) / pieces for j in (0, 1)]
            mesh = spec.add_mesh(name=f"{name}_{k + 1}")
            mesh.uservert = [v / 1000.0 for a in arc for rad in (r_in, r_out) for z in (0.0, -depth)
                             for v in (rad * math.cos(a), rad * math.sin(a), z)]
            body.add_geom(name=mesh.name, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=mesh.name, group=group)
            names.append(mesh.name)
    return names


def mount(spec, mujoco, w, group, rgba) -> tuple:
    doc = json.loads(PLACEMENT.read_text(encoding="utf-8"))
    missing = sorted(set(COLLIDE) - set(doc["pieces"]))
    if missing:
        raise SystemExit(f"placement.json has no {missing}")
    solid = []
    for name, piece in doc["pieces"].items():
        mats = piece["kit_from_stl"]
        if len(mats) != piece["count"]:
            raise SystemExit(f"placement.json places {len(mats)} {name}, and its count is {piece['count']}")
        stl = next(f for f in piece["files"] if f.endswith(".stl"))
        mesh = spec.add_mesh(name=f"mount_{name}", file=str(MOUNT / stl), scale=[0.001, 0.001, 0.001])
        hit = int(name in COLLIDE)
        for k, m in enumerate(mats):
            geom = f"mount_{name}_{k + 1}"
            spec.worldbody.add_geom(name=geom, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=mesh.name, rgba=rgba,
                                    contype=hit, conaffinity=hit, group=group, **pose(mujoco, w @ np.asarray(m)))
            if hit:
                solid.append(geom)
    return doc, solid


def block(spec, mujoco, cfg, s, u, w, group, rgba) -> dict:
    import cv2
    from sim.simcam import tag_image

    b, blk = cfg["block_mm"], cfg["block"]
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    cells = d.markerSize + 2  # the data and its black border: the tag's black square
    sticker = blk["tag_mm"] * (cells + 2) / cells  # one cell of white quiet zone each side (docs/tag-sensing.md)
    if not 0 <= blk["tag_id"] < len(d.bytesList):
        raise SystemExit(f"tag36h11 has no ID {blk['tag_id']}")
    if sticker > b:
        raise SystemExit(f"a {blk['tag_mm']} mm tag is a {sticker} mm sticker, wider than the {b} mm block")
    img = tag_image(blk["tag_id"], quiet=1 / cells)
    tex = spec.add_texture(name="block_tag", type=mujoco.mjtTexture.mjTEXTURE_2D, width=img.shape[1],
                           height=img.shape[0], nchannel=3)
    tex.data = np.ascontiguousarray(np.repeat(img[:, :, None], 3, axis=2)).tobytes()
    mat = spec.add_material(name="block_tag")
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "block_tag"
    mat.texuniform = False
    mat.texrepeat = [1, 1]

    bom = json.loads(U.BOM.read_text(encoding="utf-8"))
    grams = U.print_grams(b ** 3, 6 * b * b, bom["materials"][blk["material"]]["density_g_cm3"], bom["print"])
    xy, along = U.at(u["segs"], s["stop"]["pick_mm"])
    body = spec.worldbody.add_body(name="block", **pose(mujoco, w @ U.shift(xy[0], xy[1], u["chain_top"] + b / 2)
                                                        @ U.rot_z(heading(-along))))
    body.add_freejoint(name="block")
    body.add_geom(name="block", type=mujoco.mjtGeom.mjGEOM_BOX, size=[b / 2000.0] * 3, mass=grams / 1000.0,
                  rgba=rgba, group=group)
    body.add_geom(name="block_tag", type=mujoco.mjtGeom.mjGEOM_BOX,
                  size=[sticker / 2000.0, sticker / 2000.0, blk["sticker_mm"] / 2000.0],
                  pos=[0.0, 0.0, (b + blk["sticker_mm"]) / 2000.0], material="block_tag", contype=0, conaffinity=0,
                  density=0.0, group=group)
    return {"grams": grams, "material": blk["material"], "tag_id": blk["tag_id"], "sticker_mm": sticker,
            "cells": cells}


def look(eye, aim, up) -> tuple:
    f = np.asarray(aim, float) - eye
    f /= np.linalg.norm(f)
    x = np.cross(f, up)
    x /= np.linalg.norm(x)
    return x, np.cross(x, f), f


def quat(mujoco, m) -> np.ndarray:
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(m, dtype=float).reshape(9))
    return q


def bar(parent, mujoco, name, a, b, half, group, rgba) -> str:
    d = b - a
    z = d / np.linalg.norm(d)
    x = np.cross([1.0, 0.0, 0.0] if abs(z[2]) > 0.9 else [0.0, 0.0, 1.0], z)
    x /= np.linalg.norm(x)
    parent.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, size=[half, half, float(np.linalg.norm(d)) / 2],
                    pos=(a + b) / 2, quat=quat(mujoco, np.column_stack([x, np.cross(z, x), z])), contype=0,
                    conaffinity=0, group=group, rgba=rgba)
    return name


def lens(parent, mujoco, name, eye, aim, up, body_mm, fovy, group, rgba) -> str:
    # the camera looks along -z with +y up; its board and lens box sits behind the eye
    x, y, f = look(eye, aim, up)
    parent.add_camera(name=name, pos=eye, xyaxes=np.r_[x, y], fovy=fovy)
    half = np.asarray(body_mm, float) / 2000.0
    parent.add_geom(name=name + "_body", type=mujoco.mjtGeom.mjGEOM_BOX, size=half, pos=eye - f * half[2],
                    quat=quat(mujoco, np.column_stack([x, y, -f])), contype=0, conaffinity=0, group=group, rgba=rgba)
    return name + "_body"


def cameras(spec, mujoco, cfg, s, u, w, group, rgba) -> dict:
    from sim.bench_scene import DEFAULT_FOVY_DEG
    from sim.ik import Solver
    from sim.twin import WRIST_BODY, Twin

    reg = {c["name"]: c["solo"] for c in json.loads(CAMERAS.read_text(encoding="utf-8"))["cameras"]}
    out = {}
    for n, c in U.fixed_cameras(cfg, s, u, w).items():
        eye, post, half = c["eye"] / 1000.0, c["post"] / 1000.0, c["section_mm"] / 2000.0
        geoms = [lens(spec.worldbody, mujoco, f"cell_{n}", eye, c["aim"] / 1000.0, c["up"], c["body_mm"],
                      DEFAULT_FOVY_DEG, group, rgba)]
        # the boom runs level over the camera's body, out from the top of the post
        level = eye[2] + max(c["body_mm"]) / 1000.0 + half
        geoms.append(bar(spec.worldbody, mujoco, f"cell_{n}_post", np.r_[post[:2], 0.0], np.r_[post[:2], level + half],
                         half, group, rgba))
        if np.linalg.norm(eye[:2] - post[:2]) > half:
            geoms.append(bar(spec.worldbody, mujoco, f"cell_{n}_boom", np.r_[post[:2], level], np.r_[eye[:2], level],
                             half, group, rgba))
        out[n] = {"cfg": c, "geoms": geoms, "res": reg[c["registry"]], "rides": None}
    # the wrist camera rides the wrist roll body on its mount; the grasp frame (sim/ik.py) reports where it lands
    solver = Solver(Twin())
    site, axes, _, _ = solver._grasp_frame()
    m = solver.model
    if m.body(m.site_bodyid[site]).name != WRIST_BODY:
        raise SystemExit(f"the grasp site is not on {WRIST_BODY}, the wrist roll body the wrist camera rides")
    r = np.zeros(9)
    mujoco.mju_quat2Mat(r, m.site_quat[site])
    g, o = r.reshape(3, 3) @ axes, m.site_pos[site]
    body = spec.body("arm_" + WRIST_BODY)
    # the follower's mesh frame in the body, as the vendored model places it: millimetres there, metres here
    follower = next(x for x in body.geoms if x.meshname.endswith("wrist_roll_follower_so101_v1"))
    fr = np.zeros(9)
    mujoco.mju_quat2Mat(fr, np.asarray(follower.quat, float) / np.linalg.norm(follower.quat))
    fr, fp = fr.reshape(3, 3), np.asarray(follower.pos, float)
    for n, c in cfg["cameras"].items():
        if not isinstance(c, dict) or "post_mm" in c:
            continue
        s = seat(c, fr.T @ (o - fp) * 1000.0, -fr.T @ fp * 1000.0)
        mesh = spec.add_mesh(name=f"cell_{n}_mount", file=str(REPO / c["mount_stl"]), scale=[0.001] * 3)
        body.add_geom(name=mesh.name, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=mesh.name,
                      pos=fp + fr @ s["t"] / 1000.0, quat=quat(mujoco, fr @ s["rot"]), contype=0, conaffinity=0,
                      group=group, rgba=U.COLOURS["printed"])
        eye = fp + fr @ s["eye"] / 1000.0
        geom = lens(body, mujoco, f"cell_{n}", eye, eye + fr @ s["look"], fr @ s["up"], c["body_mm"],
                    DEFAULT_FOVY_DEG, group, rgba)
        out[n] = {"cfg": c, "geoms": [geom, mesh.name], "res": reg[c["registry"]], "rides": "arm_" + WRIST_BODY,
                  "eye_mm": g.T @ (eye - o) * 1000.0, "off_deg": s["off"], "pin_mm": s["miss"]}
    return out


def holes(path) -> list:
    # each round hole or boss of a STEP part once, though CAD often splits one into two half-cylinder faces: its
    # radius, a point on its axis and the axis, in the file's units
    ents = {int(m[1]): (m[2], m[3]) for m in re.finditer(r"#(\d+)\s*=\s*([A-Z0-9_]+)\s*\((.*?)\)\s*;",
                                                         Path(path).read_text(encoding="latin-1"), re.S)}

    def refs(i):
        return [int(x) for x in re.findall(r"#(\d+)", ents[i][1])]

    def vec(i):
        return np.array([float(x) for x in re.findall(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?",
                                                      ents[i][1].split(",", 1)[1])])

    out = []
    for i, (kind, args) in ents.items():
        if kind != "CYLINDRICAL_SURFACE":
            continue
        at, axis = refs(refs(i)[0])[:2]
        h = (float(args.rsplit(",", 1)[1]), vec(at), vec(axis) / np.linalg.norm(vec(axis)))
        if not any(math.isclose(h[0], x[0], abs_tol=1e-6) and coaxial(h, x) for x in out):
            out.append(h)
    return out


def coaxial(a, b) -> bool:
    return abs(abs(a[2] @ b[2]) - 1.0) < 1e-9 and float(np.linalg.norm(np.cross(b[1] - a[1], a[2]))) < 0.01


def wall(v, hole) -> np.ndarray:
    # the points of v on a hole's wall
    r, p, d = hole
    return v[np.abs(np.linalg.norm(np.cross(v - p, d), axis=1) - r) < 0.01]


def stl_vertices(path) -> np.ndarray:
    b = Path(path).read_bytes()
    n = int(np.frombuffer(b[80:84], "<u4")[0])
    if len(b) != 84 + 50 * n:
        raise SystemExit(f"{path} is not a binary STL")
    rec = np.frombuffer(b[84:], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return rec["v"].reshape(-1, 3).astype(float)


def module_square(hs) -> tuple:
    # the camera module's screw holes: the widest square of four parallel holes of one radius
    best = None
    for four in itertools.combinations(hs, 4):
        r, p, n = four[0]
        if any(not math.isclose(x[0], r, abs_tol=1e-6) or abs(abs(x[2] @ n) - 1.0) > 1e-9 for x in four):
            continue
        q = np.array([x[1] - ((x[1] - p) @ n) * n for x in four])
        d = sorted(float(np.linalg.norm(a - b)) for a, b in itertools.combinations(q, 2))
        square = d[0] > 0.01 and d[3] - d[0] < 0.01 and d[5] - d[4] < 0.01 and abs(d[4] - d[0] * math.sqrt(2)) < 0.01
        if square and (best is None or d[0] > best[2]):
            best = (q.mean(axis=0), n, d[0], q, four)
    if best is None:
        raise SystemExit("the wrist mount has no square of four module holes")
    return best


def seat(c, site, wrist) -> dict:
    # The hex-nut mount on the wrist roll follower, in the follower mesh's frame (mm), from the mount's geometry:
    # the face its screws come out of, the end of their holes away from the counterbores the heads sit in, flat on
    # the follower's face; its two screw holes on the follower's two; and the pin standing off that face in the
    # follower's counterbore, which says which way round. The camera's board sits on the plate, centred on the
    # module's four holes, on the face it looks out of, its eye body_mm's depth out from that face along their axis,
    # the way along it nearer the grip point; it turns, in the square's quarter turns, to put the image's up nearest
    # the wrist roll body's origin.
    f = c["follower"]
    hs = holes(REPO / c["mount_step"])
    v = stl_vertices(REPO / c["mount_stl"])
    hf, into = np.asarray(f["screw_holes_mm"], float), np.asarray(f["into"], float)
    span = float(np.linalg.norm(hf[1] - hf[0]))
    pairs = sorted(((a, b) for a, b in itertools.combinations(hs, 2)
                    if math.isclose(a[0], b[0], abs_tol=1e-6) and abs(abs(a[2] @ b[2]) - 1.0) < 1e-9
                    and abs(float(np.linalg.norm(np.cross(b[1] - a[1], a[2]))) - span) < 0.01), key=lambda x: x[0][0])
    if not pairs:
        raise SystemExit(f"the wrist mount has no two holes {span:.2f} mm apart, as the follower's are")
    screws = pairs[0]
    (r, p0, d), (_, p1, _) = screws
    bores = [h for h in hs if h[0] > r and any(coaxial(h, x) for x in screws)]
    if not bores:
        raise SystemExit("the wrist mount's screw holes have no counterbores to show which end the heads go in")
    shank = np.vstack([wall(v, x) for x in screws])
    if np.vstack([wall(v, x) for x in bores]).mean(axis=0) @ d > shank.mean(axis=0) @ d:
        d = -d
    face = float((shank @ d).max())
    pins = [h for h in hs if abs(abs(h[2] @ d) - 1.0) < 1e-9 and len(w := wall(v, h))
            and (w @ d).min() > face - 0.01 and (w @ d).max() > face + 0.01]
    if len(pins) != 1:
        raise SystemExit(f"the wrist mount has {len(pins)} pins standing off its face, not one")
    pin = pins[0][1] + (face - pins[0][1] @ d) * d
    hm = [p + (face - p @ d) * d for p in (p0, p1)]

    def frame(x, e):
        e = e - (e @ x) * x
        e = e / np.linalg.norm(e)
        return np.column_stack([x, e, np.cross(x, e)])

    fits = []
    for a, b in ((0, 1), (1, 0)):
        rot = frame(into, hf[b] - hf[a]) @ frame(d, hm[1] - hm[0]).T
        t = hf[a] - rot @ hm[0]
        miss = rot @ pin + t - np.asarray(f["pin_hole_mm"], float)
        miss = float(np.linalg.norm(miss - (miss @ into) * into))
        if miss <= f["pin_hole_r_mm"] - pins[0][0]:
            fits.append((rot, t, miss))
    if len(fits) != 1:
        raise SystemExit(f"the wrist mount's pin enters the follower's counterbore {len(fits)} ways round, not one")
    rot, t, miss = fits[0]
    centre, axis, side, q, four = module_square(hs)
    plate = np.vstack([wall(v, h) for h in four]) @ axis
    e1 = (q[1] - q[0]) / np.linalg.norm(q[1] - q[0])
    if not math.isclose(float(np.linalg.norm(q[1] - q[0])), side, abs_tol=0.01):
        e1 = (q[2] - q[0]) / np.linalg.norm(q[2] - q[0])
    best = None
    for sign in (1.0, -1.0):
        out = plate.max() if sign > 0 else plate.min()
        look = rot @ (sign * axis)
        eye = rot @ (centre + (out - centre @ axis) * axis) + t + look * c["body_mm"][2]
        to = (site - eye) / np.linalg.norm(site - eye)
        off = math.degrees(math.acos(float(np.clip(look @ to, -1.0, 1.0))))
        if best is None or off < best["off"]:
            up = max((rot @ (s * e) for e in (e1, np.cross(axis, e1)) for s in (1.0, -1.0)),
                     key=lambda e: float(e @ (wrist - eye)))
            best = {"off": off, "rot": rot, "t": t, "eye": eye, "look": look, "up": up, "miss": miss}
    return best


def build() -> dict:
    import mujoco
    from sim.bench_scene import GROUP_FIXTURE, GROUP_HIDDEN, rest_data

    layout = json.loads(U.LAYOUT.read_text(encoding="utf-8"))
    cfg = layout["cell"]
    u = U.compose(layout)
    s, cell, w, spec, _ = U.bench_scene(u)
    names = surfaces(spec, mujoco, u, w, layout["chain"]["pitch_mm"], GROUP_HIDDEN)
    doc, solid = mount(spec, mujoco, w, GROUP_FIXTURE, U.COLOURS["printed"])
    blk = block(spec, mujoco, cfg, s, u, w, GROUP_FIXTURE, U.COLOURS["printed"])
    cams = cameras(spec, mujoco, cfg, s, u, w, GROUP_FIXTURE, U.COLOURS["metal"])
    model = spec.compile()
    return {"mj": mujoco, "model": model, "data": rest_data(model), "cfg": cfg, "s": s, "cell": cell, "u": u,
            "w": w, "placement": doc, "solid": solid, "surfaces": names, "block": blk, "cameras": cams}


def stage(c, twin, ticks, blk) -> None:
    # joint and block positions set directly, for a still or a clearance: nothing here runs the cycle
    from sim.twin import JOINT_MAPS

    mujoco, model, data = c["mj"], c["model"], c["data"]
    for i, tick in ticks.items():
        data.qpos[model.jnt_qposadr[model.joint(f"arm_{JOINT_MAPS[i].model_joint}").id]] = twin.qpos_of(i, tick)[0]
    adr = model.jnt_qposadr[model.joint("block").id]
    data.qpos[adr:adr + 3] = blk[:3, 3] / 1000.0
    data.qpos[adr + 3:adr + 7] = quat(mujoco, blk[:3, :3])
    mujoco.mj_forward(model, data)


def frame_of(data, b) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = data.xmat[b].reshape(3, 3), data.xpos[b] * 1000.0
    return t


def cycle(c) -> dict:
    # the cycle's poses from sim/ik.py's Solver at the study's numbers: the gripper plumb at its grasp yaw, the
    # grip site at the study's grip and lift heights over the block at the pick and at the place
    from sim.ik import Solver
    from sim.twin import BASE_BODY, WRIST_BODY, Twin

    mujoco, model, data, s, u, w = c["mj"], c["model"], c["data"], c["s"], c["u"], c["w"]
    twin = Twin()
    solver = Solver(twin)
    b, h = c["cfg"]["block_mm"], s["heights"]
    mujoco.mj_forward(model, data)
    base = frame_of(data, model.body("arm_" + BASE_BODY).id)
    org = solver.rig._origin * 1000.0
    t = np.asarray(u["travel"], float)
    pick, along = U.at(u["segs"], s["stop"]["pick_mm"])
    place = pick + U.cross2(t, u["segs"][-1][2] - u["drive_xy"]) * np.array([-t[1], t[0]])

    def resting(xy, a, dz=0.0):
        return w @ U.shift(xy[0], xy[1], u["chain_top"] + b / 2 + dz) @ U.rot_z(heading(-a))

    def solve(xy, tdir, z, seed=None):
        q = (w @ np.r_[xy, u["floor"], 1.0])[:3]
        q[2] = z
        cr = base[:3, :3].T @ (q - base[:3, 3]) - org
        chain = heading(base[:3, :3].T @ (w[:3, :3] @ np.r_[tdir, 0.0]))
        yaw = chain + 90.0 * round((heading(cr) + 90.0 - chain) / 90.0)
        a = math.radians(yaw)
        sol = solver.solve((cr[0] + b / 2 * math.cos(a), cr[1] + b / 2 * math.sin(a), cr[2]), seed_ticks=seed,
                           plumb_yaw_deg=yaw)
        if not sol.reachable:
            raise SystemExit(f"the solver cannot reach the block at {z:.1f} mm: residual {sol.residual_mm:.2f} mm")
        return dict(sol.ticks)

    shut, wide = h["grasp_j6_tick"], twin.cals[6].frame.open_tick
    grip = solve(pick, t, h["grip_site_mm"])
    lift = solve(pick, t, h["lift_site_mm"], grip)
    put = solve(place, -t, h["grip_site_mm"])
    back = solve(place, -t, h["lift_site_mm"], put)
    home = {i: cal.rest for i, cal in twin.cals.items()}
    on_pick, on_place = resting(pick, along), resting(place, -along)
    held = resting(pick, along, h["lift_site_mm"] - h["grip_site_mm"])
    swing = {**lift, 1: round((lift[1] + back[1]) / 2), 6: shut}
    # the block rides the jaws through the swing as it sits in them at the lift
    wrist = model.body("arm_" + WRIST_BODY).id
    stage(c, twin, {**lift, 6: shut}, held)
    rel = np.linalg.inv(frame_of(data, wrist)) @ held
    stage(c, twin, swing, held)
    poses = {"home": (home, on_pick), "pre-grasp": ({**lift, 6: wide}, on_pick), "grasp": ({**grip, 6: shut}, on_pick),
             "lift": ({**lift, 6: shut}, held), "swing": (swing, frame_of(data, wrist) @ rel),
             "place": ({**put, 6: shut}, on_place)}
    trig, a_trig = U.at(u["segs"], s["stop"]["trigger_mm"])
    moments = [("bench", "trigger", home, resting(trig, a_trig)), ("bench", "zone", home, on_pick),
               ("bench", "place", home, on_place), ("wrist", "pre-grasp", *poses["pre-grasp"]),
               ("low", "lift", *poses["lift"])]
    stage(c, twin, home, on_pick)
    return {"twin": twin, "poses": poses, "moments": moments}


def triangles(c, g) -> np.ndarray:
    # a mesh geom's triangles in the world, in metres
    model, data = c["model"], c["data"]
    i = model.geom_dataid[g]
    v = model.mesh_vert[model.mesh_vertadr[i]:model.mesh_vertadr[i] + model.mesh_vertnum[i]].astype(float)
    return (data.geom_xpos[g] + v @ data.geom_xmat[g].reshape(3, 3).T)[
        model.mesh_face[model.mesh_faceadr[i]:model.mesh_faceadr[i] + model.mesh_facenum[i]]]


def order(pts) -> np.ndarray:
    # points in space order, so that each run of BLOCK of them lies close together
    cell = np.floor((pts - pts.min(axis=0)) / (4 * STEP_MM / 1000.0)).astype(np.int64)
    return pts[np.lexsort(cell.T[::-1])]


def fine(tri) -> np.ndarray:
    # points on triangles, none further than STEP_MM from the next: each cut across its longest edge until no edge is
    # longer than that
    out, step = [], STEP_MM / 1000.0
    while len(tri):
        e = np.linalg.norm(tri - np.roll(tri, -1, axis=1), axis=2)
        k = e.argmax(axis=1)
        long = e[np.arange(len(e)), k] > step
        out.append(tri[~long].reshape(-1, 3))
        t = np.take_along_axis(tri[long], ((k[long, None] + np.arange(3)) % 3)[:, :, None], axis=1)
        m = (t[:, 0] + t[:, 1]) / 2
        tri = np.concatenate([np.stack([t[:, 0], m, t[:, 2]], axis=1), np.stack([m, t[:, 1], t[:, 2]], axis=1)])
    return order(np.unique(np.vstack(out), axis=0))


def faces(c, g) -> np.ndarray:
    # points on a box geom's faces in the world, on a grid STEP_MM apart
    model, data = c["model"], c["data"]
    cache = c.setdefault("faces", {})
    if g not in cache:
        size = model.geom_size[g]
        k = [np.linspace(-x, x, math.ceil(2000.0 * x / STEP_MM) + 1) for x in size]
        out = []
        for a in range(3):
            b, d = (j for j in range(3) if j != a)
            grid = np.array(np.meshgrid(k[b], k[d], indexing="ij")).reshape(2, -1).T
            for sign in (-1.0, 1.0):
                f = np.zeros((len(grid), 3))
                f[:, a], f[:, b], f[:, d] = sign * size[a], grid[:, 0], grid[:, 1]
                out.append(f)
        cache[g] = np.vstack(out)
    return data.geom_xpos[g] + cache[g] @ data.geom_xmat[g].reshape(3, 3).T


def inside(pts, size) -> float:
    # mm from a box, centred and square in its own frame, out to the nearest of pts in that frame; negative inside
    q = np.abs(pts) - size
    return float((np.linalg.norm(np.maximum(q, 0.0), axis=1) + np.minimum(q.max(axis=1), 0.0)).min()) * 1000.0


def bounds(tri, lo, hi) -> np.ndarray:
    # how far each triangle's bounds lie from the box lo..hi
    return np.linalg.norm(np.maximum(np.maximum(lo - tri.max(axis=1), tri.min(axis=1) - hi), 0.0), axis=1)


def closest(p, q, cap) -> float:
    # metres between the nearest of two point sets in space order, or cap if none are nearer: a block of one
    # against a block of the other only while their bounds are nearer than the best yet
    cuts = [np.arange(0, len(x), BLOCK) for x in (p, q)]
    lo = [np.minimum.reduceat(x, k, axis=0) for x, k in zip((p, q), cuts)]
    hi = [np.maximum.reduceat(x, k, axis=0) for x, k in zip((p, q), cuts)]
    lb = np.linalg.norm(np.maximum(np.maximum(lo[0][:, None] - hi[1][None], lo[1][None] - hi[0][:, None]), 0.0), axis=2)
    best = cap
    for f in np.argsort(lb, axis=None):
        i, j = divmod(int(f), lb.shape[1])
        if lb[i, j] >= best:
            break
        k, n = p[i * BLOCK:(i + 1) * BLOCK], q[j * BLOCK:(j + 1) * BLOCK]
        k, n = k - k[0], n - k[0]
        d2 = (k * k).sum(axis=1)[:, None] + (n * n).sum(axis=1)[None] - 2.0 * k @ n.T
        best = min(best, math.sqrt(max(float(d2.min()), 0.0)))
    return best


def apart(c, a, b, cap) -> float:
    # mm between geoms a and b, or cap if they are at least that far apart. A box is exact, and negative for
    # anything inside it; a mesh is its vertices, then points STEP_MM apart on its triangles near enough to matter.
    # A part wholly inside a mesh reads as clear of it.
    mujoco, model, data = c["mj"], c["model"], c["data"]
    box, kind = mujoco.mjtGeom.mjGEOM_BOX, model.geom_type
    if {kind[a], kind[b]} - {box, mujoco.mjtGeom.mjGEOM_MESH}:
        raise SystemExit(f"no clearance between {model.geom(a).name} and {model.geom(b).name}: boxes and meshes only")
    if kind[b] == box and (kind[a] != box or model.geom_size[a].sum() < model.geom_size[b].sum()):
        a, b = b, a
    if kind[a] == box:
        r, o, size = data.geom_xmat[a].reshape(3, 3), data.geom_xpos[a], model.geom_size[a]
        if kind[b] == box:
            return min(cap, inside((faces(c, b) - o) @ r, size))
        t = (triangles(c, b) - o) @ r
        best = min(cap, inside(t.reshape(-1, 3), size))
        t = t[bounds(t, -size, size) < best / 1000.0]
        return min(best, inside(fine(t), size)) if len(t) else best
    p, q, best = triangles(c, a), triangles(c, b), cap / 1000.0
    for _ in range(2):
        p = p[bounds(p, q.min(axis=(0, 1)), q.max(axis=(0, 1))) < best]
        q = q[bounds(q, p.min(axis=(0, 1)), p.max(axis=(0, 1))) < best] if len(p) else q[:0]
        if not len(q):
            return best * 1000.0
        best = closest(order(np.unique(p.reshape(-1, 3), axis=0)), order(np.unique(q.reshape(-1, 3), axis=0)), best)
    return closest(fine(p), fine(q), best) * 1000.0


def solids(c, geoms) -> list:
    # one of each mesh on each body: the model draws every arm part twice, to see and to collide
    model, seen, out = c["model"], set(), []
    for g in geoms:
        key = (model.geom_bodyid[g], model.geom_type[g], model.geom_dataid[g], *np.round(model.geom_pos[g], 9),
               *np.round(model.geom_quat[g], 9))
        if key not in seen:
            seen.add(key)
            out.append(g)
    return out


def clearance(c, cyc) -> dict:
    # each camera's body, post and boom against the arm, with the wrist camera and its mount, and the block through
    # the cycle's poses; the wrist camera and its mount, bolted to the wrist roll body, against the rest of the arm,
    # the block, the carrying surface and the U's mount. Points, not mj_geomDistance: that gives one of the arm's
    # hulls a distance of zero to a boom 0.26 m away, and it sees a mesh only as its convex hull.
    model = c["model"]
    owner = [model.body(model.geom_bodyid[g]).name for g in range(model.ngeom)]
    riders = [model.geom(n).id for cam in c["cameras"].values() if cam["rides"] for n in cam["geoms"]]
    arm = solids(c, [g for g in range(model.ngeom) if owner[g].startswith("arm_")
                     and (model.geom_type[g] == c["mj"].mjtGeom.mjGEOM_MESH or g in riders)])
    fixed = [model.geom(n).id for n in ("block", *c["surfaces"], *c["solid"])]
    out = {n: math.inf for n in c["cameras"]}
    for ticks, blk in cyc["poses"].values():
        stage(c, cyc["twin"], ticks, blk)
        for n, cam in c["cameras"].items():
            near = [g for g in arm if owner[g] != cam["rides"]] + (fixed if cam["rides"] else fixed[:1])
            for name in cam["geoms"]:
                for g in near:
                    out[n] = apart(c, model.geom(name).id, g, out[n])
    stage(c, cyc["twin"], *cyc["poses"]["home"])
    return out


def jaw(c, cam) -> tuple:
    # the wrist camera and its mount against the moving jaw, through the jaw's whole travel in the model, a degree
    # at a time: mm at the closest, and the jaw's angle there
    from sim.twin import JOINT_MAPS

    mujoco, model, data = c["mj"], c["model"], c["data"]
    j = model.joint(f"arm_{JOINT_MAPS[6].model_joint}").id
    adr, (lo, hi) = model.jnt_qposadr[j], model.jnt_range[j]
    moving = solids(c, [g for g in range(model.ngeom) if model.geom_bodyid[g] == model.jnt_bodyid[j]
                        and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH])
    keep, best = data.qpos[adr], (math.inf, lo)
    try:
        for q in np.linspace(lo, hi, math.ceil(math.degrees(hi - lo)) + 1):
            data.qpos[adr] = q
            mujoco.mj_kinematics(model, data)
            d = best[0]
            for name in cam["geoms"]:
                for g in moving:
                    d = apart(c, model.geom(name).id, g, d)
            if d < best[0]:
                best = (d, q)
    finally:
        data.qpos[adr] = keep
        mujoco.mj_forward(model, data)
    return best[0], math.degrees(best[1]), math.degrees(lo), math.degrees(hi)


def moments(c, cyc):
    mujoco = c["mj"]
    opt = mujoco.MjvOption()
    mujoco.mjv_defaultOption(opt)
    groups(opt)
    rs = {}
    try:
        for cam, moment, ticks, blk in cyc["moments"]:
            res = c["cameras"][cam]["res"]
            key = (res["width"], res["height"])
            if key not in rs:
                rs[key] = mujoco.Renderer(c["model"], height=key[1], width=key[0])
            stage(c, cyc["twin"], ticks, blk)
            yield cam, moment, measure(c, rs[key], opt, cam, res)
    finally:
        for r in rs.values():
            r.close()
        stage(c, cyc["twin"], *cyc["poses"]["home"])


def shoot(c, r, opt, cam) -> np.ndarray:
    r.update_scene(c["data"], camera=cam, scene_option=opt)
    return r.render()


def measure(c, r, opt, name, res) -> dict:
    import cv2

    mujoco, model, data = c["mj"], c["model"], c["data"]
    W, H, cam = res["width"], res["height"], f"cell_{name}"
    g = model.geom("block_tag").id
    half = c["cfg"]["block"]["tag_mm"] / 2000.0
    rg = data.geom_xmat[g].reshape(3, 3)
    pts = [data.geom_xpos[g] + rg @ [sx * half, sy * half, model.geom_size[g][2]]
           for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    k = model.camera(cam).id
    rc, pc = data.cam_xmat[k].reshape(3, 3), data.cam_xpos[k]
    f = H / 2 / math.tan(math.radians(model.cam_fovy[k]) / 2)
    v = np.array([rc.T @ (p - pc) for p in pts])
    uv = np.c_[W / 2 + f * v[:, 0] / -v[:, 2], H / 2 - f * v[:, 1] / -v[:, 2]]
    inside = bool((v[:, 2] < 0).all() and (uv >= 0).all() and (uv[:, 0] < W).all() and (uv[:, 1] < H).all())
    rgb = shoot(c, r, opt, cam)
    r.enable_segmentation_rendering()
    seg = shoot(c, r, opt, cam)
    r.disable_segmentation_rendering()
    mask = np.zeros((H, W), np.uint8)
    cv2.fillConvexPoly(mask, np.round(uv).astype(np.int32), 1)
    hit = seg[mask.astype(bool)]
    geom = hit[:, 1] == int(mujoco.mjtObj.mjOBJ_GEOM)
    by = Counter("arm" if geom[i] and model.body(model.geom_bodyid[hit[i, 0]]).name.startswith("arm_") else
                 model.geom(hit[i, 0]).name if geom[i] else "background"
                 for i in np.flatnonzero(~(geom & (hit[:, 0] == g))))
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11),
                                  cv2.aruco.DetectorParameters())
    _, ids, _ = det.detectMarkers(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
    side = float(np.linalg.norm(uv - np.roll(uv, 1, axis=0), axis=1).min())
    return {"px_cell": side / c["block"]["cells"], "inside": inside, "tag_px": int(mask.sum()), "hidden": by,
            "decoded": ids is not None and c["block"]["tag_id"] in ids.ravel(), "rgb": rgb}


def arm_base(c) -> tuple:
    from sim.twin import BASE_BODY

    model, data = c["model"], c["data"]
    b = model.body("arm_" + BASE_BODY).id
    want = c["w"] @ np.asarray(c["placement"]["arm_base"])
    off = float(np.linalg.norm(data.xpos[b] * 1000.0 - want[:3, 3]))
    rel = data.xmat[b].reshape(3, 3).T @ want[:3, :3]
    # the angle from both its sine and cosine: placement.json's rotation is rounded to six places, and through an
    # arccos alone that rounding reads as hundredths of a degree
    axis = np.array([rel[2, 1] - rel[1, 2], rel[0, 2] - rel[2, 0], rel[1, 0] - rel[0, 1]])
    return off, math.degrees(math.atan2(float(np.linalg.norm(axis)) / 2.0, (np.trace(rel) - 1.0) / 2.0))


def settle(c) -> dict:
    mujoco, model, data = c["mj"], c["model"], c["data"]
    owner = [model.body(model.geom_bodyid[g]).name for g in range(model.ngeom)]
    blk = model.geom("block").id
    under = {model.geom(n).id for n in c["surfaces"]}
    joints = [model.jnt_qposadr[model.actuator_trnid[a, 0]] for a in range(model.nu)]
    # home is the twin's calibrated rest, which rest_data poses: nothing in the U cell defines another
    data.ctrl[:] = data.qpos[joints]
    home = data.qpos[joints].copy()
    adr = model.jnt_qposadr[model.joint("block").id]
    bid = model.body("block").id
    p0, z0 = data.qpos[adr:adr + 3].copy(), data.xmat[bid].reshape(3, 3)[:, 2].copy()
    hulls = sum(1 for g in range(model.ngeom) if owner[g].startswith("arm_") and model.geom_contype[g])
    out = {"move_mm": 0.0, "tilt_deg": 0.0, "sag_deg": 0.0, "on": 0, "other": Counter(), "hulls": hulls}
    for _ in range(round(SETTLE_S / model.opt.timestep)):
        mujoco.mj_step(model, data)
        out["move_mm"] = max(out["move_mm"], float(np.linalg.norm(data.qpos[adr:adr + 3] - p0)) * 1000.0)
        z = data.xmat[bid].reshape(3, 3)[:, 2]
        out["tilt_deg"] = max(out["tilt_deg"], math.degrees(math.acos(min(1.0, float(z @ z0)))))
        out["sag_deg"] = max(out["sag_deg"], math.degrees(float(np.abs(data.qpos[joints] - home).max())))
        for g1, g2 in zip(data.contact.geom1, data.contact.geom2):
            if blk in (g1, g2) and (g1 + g2 - blk) in under:
                out["on"] += 1
            else:
                out["other"][tuple(sorted((owner[g1], owner[g2])))] += 1
    out["arm"] = {k: v for k, v in out["other"].items() if any(n.startswith("arm_") for n in k)}
    return out


def selftest() -> int:
    c = build()
    off, ang = arm_base(c)
    r = settle(c)
    blk = c["block"]
    checks = [
        (f"arm base vs placement.json's arm_base: {off:.4f} mm, {ang:.4f} deg (limits {BASE_MM}, {BASE_DEG})",
         off < BASE_MM and ang < BASE_DEG),
        (f"block, {blk['grams']:.2f} g ({blk['material']} at bom.json's density and print settings), tag36h11 "
         f"ID {blk['tag_id']} on a {blk['sticker_mm']:.1f} mm sticker: in {SETTLE_S:g} s it moves {r['move_mm']:.4f} "
         f"mm and tilts {r['tilt_deg']:.4f} deg (limits {MOVE_MM}, {TILT_DEG})",
         r["move_mm"] < MOVE_MM and r["tilt_deg"] < TILT_DEG),
        (f"contacts: block on the surface {r['on']} times over the run; anything else "
         f"{dict(r['other']) or 'none'}", r["on"] > 0 and not r["other"]),
        (f"home (the twin's calibrated rest; the cell defines none): its {r['hulls']} collision hulls touch "
         f"{dict(r['arm']) or 'nothing'}; the servos hold it within {r['sag_deg']:.4f} deg",
         r["hulls"] > 0 and not r["arm"]),
    ]
    cyc = cycle(c)
    gap = clearance(c, cyc)
    mm = c["cell"].bench.to_m * 1000.0
    for n, cam in c["cameras"].items():
        e, res = cam["eye_mm"] if cam["rides"] else cam["cfg"]["eye_mm"], cam["res"]
        desk = cam["rides"] or c["cell"].bench.on_table(*(cam["cfg"]["post"][:2] / mm))
        where = (f"grasp frame ({e[0]:.1f}, {e[1]:.1f}, {e[2]:.1f}) mm on the wrist mount, {cam['off_deg']:.1f} deg "
                 f"off the grip point, the mount's pin {cam['pin_mm']:.2f} mm off its counterbore's axis"
                 if cam["rides"] else
                 f"cell frame ({e[0]:.0f}, {e[1]:.0f}, {e[2]:.0f}) mm off a post at "
                 f"({cam['cfg']['post_mm'][0]:.0f}, {cam['cfg']['post_mm'][1]:.0f}) "
                 f"{'on the desk' if desk else 'OFF THE DESK'}")
        near = (", the block, the carrying surface and the U's mount" if cam["rides"] else
                " (its wrist camera too) and the block")
        checks.append((f"camera {n} at {where}, {res['width']}x{res['height']}: its body and holder clear the arm"
                       f"{near} by {gap[n]:.1f} mm over {', '.join(cyc['poses'])}", bool(desk) and gap[n] > 0))
        if cam["rides"]:
            d, at, lo, hi = jaw(c, cam)
            checks.append((f"camera {n}'s body and mount clear the moving jaw by {d:.1f} mm through its travel, "
                           f"{lo:.0f} to {hi:.0f} deg, closest at {at:.0f} deg", d > 0))
    floor = c["cfg"]["cameras"]["floor_px_per_cell"]
    for cam, moment, m in moments(c, cyc):
        checks.append((f"{cam} at {moment}: {m['px_cell']:.1f} px/cell (floor {floor:g}), "
                       f"{'decodes' if m['decoded'] else 'does NOT decode'} ID {blk['tag_id']}, tag "
                       f"{'in frame' if m['inside'] else 'OUT OF FRAME'}, hidden "
                       f"{dict(m['hidden']) or 'nowhere'} of its {m['tag_px']} px",
                       m["inside"] and m["px_cell"] >= floor and m["decoded"] and not m["hidden"]))
    print(f"mount pieces that collide: {', '.join(c['solid'])}; the rest are drawn only")
    for text, ok in checks:
        print(f"{'PASS' if ok else 'FAIL'}  {text}")
    return 0 if all(ok for _, ok in checks) else 1


def overview(c):
    mujoco = c["mj"]
    f = U.fit(c["cell"], c["u"], c["w"])
    ov = c["cfg"]["overview"]
    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.lookat[:] = np.r_[(f["lo"] + f["hi"]) / 2000.0, f["top"] / 2000.0]
    cam.azimuth = c["s"]["desk"]["u_yaw_deg"] + ov["azimuth_from_top_run_deg"]
    cam.elevation, cam.distance = ov["elevation_deg"], ov["distance_m"]
    return cam


def groups(opt) -> None:
    from sim.bench_scene import GROUP_HIDDEN

    opt.geomgroup[:] = 1
    opt.geomgroup[GROUP_HIDDEN] = 0
    opt.sitegroup[:] = 0


def stills() -> int:
    from sim.bench_scene import _write_png

    c = build()
    mujoco, model = c["mj"], c["model"]
    out = U.kit() / "derived" / "stills"
    out.mkdir(parents=True, exist_ok=True)
    opt = mujoco.MjvOption()
    mujoco.mjv_defaultOption(opt)
    groups(opt)
    with mujoco.Renderer(model, height=model.vis.global_.offheight, width=model.vis.global_.offwidth) as r:
        r.update_scene(c["data"], camera=overview(c), scene_option=opt)
        path = out / STILL
        _write_png(path, r.render())
    print(f"still: {path}")
    for cam, moment, m in moments(c, cycle(c)):
        path = out / f"u_cell_{cam}_{moment}.png"
        _write_png(path, m["rgb"])
        print(f"still: {path}")
    return 0


def view() -> int:
    import mujoco.viewer

    c = build()
    cam = overview(c)
    print("opening the MuJoCo viewer - close the window to exit")
    with mujoco.viewer.launch_passive(c["model"], c["data"]) as v:
        groups(v.opt)
        v.cam.lookat[:] = cam.lookat
        v.cam.azimuth, v.cam.elevation, v.cam.distance = cam.azimuth, cam.elevation, cam.distance
        while v.is_running():
            v.sync()
            time.sleep(FRAME_S)
    return 0


def main() -> int:
    cmd = sys.argv[1] if len(sys.argv) > 1 else "selftest"
    run = {"selftest": selftest, "stills": stills, "view": view}.get(cmd)
    if run is None:
        print("usage: uv run python -I sim/ucell/scene.py [selftest|stills|view]")
        return 2
    return run()


if __name__ == "__main__":
    sys.exit(main())
