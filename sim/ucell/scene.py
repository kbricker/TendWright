import hashlib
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
FRAME_S = 1 / 30  # the viewer's refresh
STEP_MM = 0.5  # the surface spacing the camera clearances are measured on: each is good to about this
BLOCK = 256  # points the clearance takes at a time
# The treadmill, cad/conveyor/sim_conveyor.py's technique, and its own checks. A contact from the block has to leave a
# surface's commanded speed alone inside one step, or the friction is no longer the chain's: every surface carries
# this much mass at the chain line, a slide's armature or a bend's hinge armature over its radius squared.
ARMATURE_KG = 50.0
DRIVE_ERR = 0.01  # a surface's speed at its middle, read back through its Jacobian, against the line's
STILL_QVEL = 1e-5  # unloaded and stopped, one step leaves every surface this still
HOLD = 0.01  # under the block, one step at speed changes no surface's speed by more than this share of it
HOLD_S = 0.05  # how long the block rides each surface, from rest, before the hold is read
REST_S = 0.5  # after the line stops, how long the ride waits for the block to come to rest
REST_MM_S = 0.01  # the block at rest: under a hundredth of a mm in a second
LINK_MM = 0.001  # a drawn link against where the line's phase puts it: float rounding only
HULL = 1.05  # a U part collides as its convex hull only if the hull adds no more than this to its volume


def heading(v) -> float:
    return math.degrees(math.atan2(v[1], v[0]))


def pose(mujoco, t) -> dict:
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(t[:3, :3], dtype=float).reshape(9))
    return {"pos": t[:3, 3] / 1000.0, "quat": q}


def surfaces(spec, mujoco, u, w, group) -> tuple:
    # The top run's carrying surface, a treadmill: each piece on a joint that every step drives at the line's speed
    # and puts back at rest, so it carries what rests on it by friction and never walks out from under it. A straight
    # slides along the way the chain carries on it, its body's x; a bend turns on a hinge about its pivot. A bend is
    # a square box, a corner on the pivot and two sides along the bend's ends: a quarter turn's whole sector out to
    # the chain's outer edge, and nothing of the straights beside it. It also covers ground inside the chain's inner
    # edge and past its outer edge at the corner, where the block can't reach. Box on box is MuJoCo's exact collision:
    # a bend as mesh, as pieces side by side or as one hull, lost corners of the block's footprint between steps,
    # sinking it up to 2.4 mm and jolting its speed up to 30%. The pieces touch what rests on them, never each other.
    # The chain doesn't creep under what it carries, so neither may a surface: its contact is as stiff as the step
    # allows, a time constant of two steps, and takes precedence over what rests on it (priority), whose own contacts
    # elsewhere keep theirs. At MuJoCo's default 0.02 s the block trailed each change of the line's speed by 0.36 mm.
    stiff = {"solref": [2 * spec.option.timestep, 1.0], "priority": 1}
    lo, hi = u["link"]["lo"], u["link"]["hi"]
    top, depth = u["chain_top"], hi[2] - lo[2]
    names, drives, count, start = [], [], Counter(), 0.0
    for seg in u["segs"]:
        kind = "straight" if seg[0] == "line" else "bend"
        count[kind] += 1
        name = f"surface_{kind}_{count[kind]}"
        length = U.seg_len(seg)
        mid, along = U.at(u["segs"], start + length / 2)
        # the path runs from the drive; the top run carries toward it. The point is in metres in the world.
        drive = {"name": name, "from_mm": start, "to_mm": start + length,
                 "point": (w @ np.r_[mid, top, 1.0])[:3] / 1000.0, "carry": w[:3, :3] @ np.r_[-along, 0.0]}
        start += length
        if kind == "straight":
            body = spec.worldbody.add_body(name=name, **pose(mujoco, w @ U.shift(mid[0], mid[1], top)
                                                             @ U.rot_z(heading(-along))))
            body.add_joint(name=name, type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1.0, 0.0, 0.0], armature=ARMATURE_KG)
            body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX,
                          size=[length / 2000.0, (hi[1] - lo[1]) / 2000.0, depth / 2000.0],
                          pos=[0.0, (hi[1] + lo[1]) / 2000.0, -depth / 2000.0], contype=1, conaffinity=0, group=group,
                          **stiff)
            names.append(name)
            # qvel per mm/s of line speed, and mm of travel at the chain line per unit of qpos
            drives.append({**drive, "gain": 0.001, "reach_mm": 1000.0})
            continue
        _, c, r, a0, a1 = seg
        # a link's left side, seen along the way it is carried, lies outward of the path where the path turns left
        sgn = math.copysign(1.0, a1 - a0)
        r_out = max(r + sgn * lo[1], r + sgn * hi[1])
        if not math.isclose(abs(a1 - a0), math.pi / 2):
            raise SystemExit(f"{name} turns {math.degrees(abs(a1 - a0)):.1f} deg: its square carries a quarter turn")
        m = (a0 + a1) / 2
        body = spec.worldbody.add_body(name=name, **pose(mujoco, w @ U.shift(c[0], c[1], top)))
        body.add_joint(name=name, type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0.0, 0.0, 1.0],
                       armature=ARMATURE_KG * (r / 1000.0) ** 2)
        body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, size=[r_out / 2000.0, r_out / 2000.0, depth / 2000.0],
                      contype=1, conaffinity=0, group=group, **stiff,
                      **pose(mujoco, U.shift(r_out / math.sqrt(2) * math.cos(m), r_out / math.sqrt(2) * math.sin(m),
                                             -depth / 2) @ U.rot_z(math.degrees(m) - 45.0)))
        names.append(name)
        # the top run turns back the way the path came round the pivot; drive() checks the sign through the Jacobian
        drives.append({**drive, "gain": -sgn / r, "reach_mm": r})
    return names, drives


def chain(spec, mujoco, u, w, group, rgba) -> list:
    # the kit's chain links, top run and return, as u_desk.py's composer lays them, each on a mocap body of its own at
    # its station round the loop, so draw() can move them with the line; drawn only
    meshes, links = {}, {}
    for i in u["insts"]:
        if i["role"] != "chain":
            continue
        if i["part"] not in meshes:
            mesh = spec.add_mesh(name=f"link_{len(meshes) + 1}", scale=[0.001] * 3,
                                 file=str(U.kit() / "derived" / u["k63"].parts[i["part"]]["mesh"]))
            meshes[i["part"]] = mesh.name
        if i["link"] not in links:
            links[i["link"]] = (spec.worldbody.add_body(name=f"chain_link_{i['link'] + 1}", mocap=True,
                                                        **pose(mujoco, w @ u["loop_frame"](i["s"]))), i["s"])
        body = links[i["link"]][0]
        body.add_geom(name=f"{body.name}_{len(body.geoms) + 1}", type=mujoco.mjtGeom.mjGEOM_MESH,
                      meshname=meshes[i["part"]], contype=0, conaffinity=0, group=group, rgba=rgba,
                      **pose(mujoco, i["rel"]))
    return [(b.name, s) for b, s in links.values()]


def mount(spec, mujoco, w, group, rgba, doc) -> tuple:
    # doc is placement.json as read; a piece whose STL is not the one build_mount.py wrote beside it is refused
    missing = sorted(set(COLLIDE) - set(doc["pieces"]))
    if missing:
        raise SystemExit(f"placement.json has no {missing}")
    for name, piece in doc["pieces"].items():
        stl = next(f for f in piece["files"] if f.endswith(".stl"))
        got = hashlib.sha256((MOUNT / stl).read_bytes()).hexdigest()
        if got != piece.get("mesh_sha256"):
            raise SystemExit(f"mount piece {name}: {stl} is not the mesh placement.json records (sha256 {got}, "
                             f"recorded {piece.get('mesh_sha256')}): rebuild the mount with cad/ke50/build_mount.py")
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
        # a fixed rig is a solid the arm collides with, as the U's mount is: its body, post and boom
        for g in geoms:
            spec.geom(g).contype = spec.geom(g).conaffinity = 1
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


def volume(tri) -> float:
    return abs(float(np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum())) / 6.0


def hull_ratio(mujoco, tri) -> float:
    # the convex hull MuJoCo would collide for a part, by its own hull, against the part's volume
    v, f = np.unique(tri.reshape(-1, 3), axis=0, return_inverse=True)
    spec = mujoco.MjSpec()
    spec.add_mesh(name="part", uservert=v.reshape(-1).tolist(), userface=f.reshape(-1).tolist())
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname="part")
    m = spec.compile()
    g = m.mesh_graph[m.mesh_graphadr[0]:]
    nv, nf = int(g[0]), int(g[1])
    hull = m.mesh_vert[:m.mesh_vertnum[0]].astype(float)[g[2 + 3 * nv + 3 * nf:2 + 3 * nv + 6 * nf].reshape(-1, 3)]
    return volume(hull) / volume(tri)


def fill(tri, cell) -> np.ndarray:
    # boxes, rows of lo and hi in the part's own frame, that fill a closed mesh: a ray along one axis up each column
    # of a grid cell square, its crossings paired into runs, and a run alike in neighbouring columns merged into one
    # box. Exact along the ray, good to half a cell across it; along the axis whose boxes come nearest the part's
    # volume. A wall the rays run along is drawn whole cells thick, a cell too thick or too thin where its faces fall
    # off the grid: the side plates' 3 mm walls came out 10% over and, their mirror, 10% under along the fewest-box
    # axis. Across a wall its faces are exact
    pts = tri.reshape(-1, 3)
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    best = None
    for ax in range(3):
        a, b = (k for k in range(3) if k != ax)
        # the column centres stand off every vertex, so no ray runs along an edge
        xs = np.arange(lo[a] + cell / 2, hi[a], cell) + cell * 1e-3 * math.sqrt(2)
        ys = np.arange(lo[b] + cell / 2, hi[b], cell) + cell * 1e-3 * math.sqrt(3)
        p, e1, e2 = tri[:, 0], tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
        det = e1[:, a] * e2[:, b] - e1[:, b] * e2[:, a]
        span = (np.abs(det) > 1e-12, tri[:, :, a].min(axis=1), tri[:, :, a].max(axis=1))
        runs = {}
        for i, x in enumerate(xs):
            k = span[0] & (span[1] <= x) & (span[2] >= x)
            if not k.any():
                continue
            o, f1, f2, d = p[k], e1[k], e2[k], det[k]
            dx, dy = x - o[:, a], ys[:, None] - o[None, :, b]
            s = (dx * f2[:, b] - dy * f2[:, a]) / d
            t = (dy * f1[:, a] - dx * f1[:, b]) / d
            hit = (s >= 0) & (t >= 0) & (s + t <= 1)
            z = o[:, ax] + s * f1[:, ax] + t * f2[:, ax]
            for j in np.nonzero(hit.any(axis=1))[0]:
                zs = np.sort(z[j, hit[j]])
                if len(zs) % 2:
                    raise SystemExit(f"a ray through a part crosses its surface {len(zs)} times: the mesh is not closed")
                for z0, z1 in zs.reshape(-1, 2):
                    runs.setdefault((round(float(z0), 6), round(float(z1), 6)), set()).add((i, int(j)))
        out = []
        for (z0, z1), left in runs.items():
            for i, j in sorted(left):
                if (i, j) not in left:
                    continue
                k = j
                while (i, k + 1) in left:
                    k += 1
                n = i
                while all((n + 1, y) in left for y in range(j, k + 1)):
                    n += 1
                left -= {(x, y) for x in range(i, n + 1) for y in range(j, k + 1)}
                box = np.zeros((2, 3))
                box[:, a] = lo[a] + i * cell, min(hi[a], lo[a] + (n + 1) * cell)
                box[:, b] = lo[b] + j * cell, min(hi[b], lo[b] + (k + 1) * cell)
                box[:, ax] = z0, z1
                out.append(box)
        miss = abs(sum(float(np.prod(z - a)) for a, z in out) / volume(tri) - 1.0)
        if best is None or miss < best[0]:
            best = (miss, out)
    return np.array(best[1])


def collide(spec, mujoco, u, w, swept) -> list:
    # The U's parts the arm can reach: those within the study's NEAR_REACH_MM (its search round the jaws at the grasp)
    # of the arm's hulls anywhere along its path, by their bounds, so a few more than need be. They collide with the
    # arm and the block, never with the carrying surfaces or each other: each as its convex hull where that is within
    # HULL of its volume, else as boxes on a grid as coarse as its distance from the path allows. No box strays further
    # from its part than the grid's half diagonal, held to half that distance, so a box never meets the path the part
    # misses; what the grid leaves out of a part is the part's own, no nearer the path than it. The finest grid is the
    # study's NEAR_MM
    from cad.ke50.u_cell import NEAR_MM, NEAR_REACH_MM
    from sim.bench_scene import GROUP_HIDDEN

    lo, hi = swept
    hulls, fills, out = {}, {}, []
    # by name from the spec's own list: once the spec has compiled, MuJoCo 3.11's spec.geom(name) can hand back
    # another geom
    drawn = {g.name: g for g in spec.geoms}
    for n, i in enumerate(u["insts"]):
        if i["role"] == "chain":
            continue
        box = np.array(list(itertools.product(*zip(i["lo"], i["hi"]))), float)
        box = box @ w[:3, :3].T + w[:3, 3]
        a, z = box.min(axis=0), box.max(axis=0)
        d = float(np.linalg.norm(np.maximum(0.0, np.maximum(a - hi, lo - z)), axis=1).min())
        if d >= NEAR_REACH_MM:
            continue
        if i["part"] not in hulls:
            hulls[i["part"]] = hull_ratio(mujoco, U.tris(u["k63"], i["part"]))
        cell = NEAR_MM * 2 ** max(0, math.floor(math.log2(max(d / math.sqrt(2), NEAR_MM) / NEAR_MM)))
        ratio, t = hulls[i["part"]], w @ i["t"]
        while ratio > HULL:
            if (i["part"], cell) not in fills:
                tri = U.tris(u["k63"], i["part"])
                fills[i["part"], cell] = (fill(tri, cell), volume(tri))
            if len(fills[i["part"], cell][0]) or cell <= NEAR_MM:
                break
            # a part narrower than half the grid's cell has no column for a ray to run up: the grid halves for it
            cell /= 2
        if ratio <= HULL or not len(fills[i["part"], cell][0]):
            # within HULL of its volume, or too small for the finest grid to fill: its convex hull
            g = drawn[f"u_{n}"]
            g.contype, g.conaffinity = 1, 0
            out.append({"n": n, "part": i["part"], "mm": d, "hull": ratio, "cell": None, "boxes": 0, "fill": None})
            continue
        boxes, vol = fills[i["part"], cell]
        for k, (a, z) in enumerate(boxes):
            spec.worldbody.add_geom(name=f"u_{n}_{k}", type=mujoco.mjtGeom.mjGEOM_BOX, size=(z - a) / 2000.0,
                                    **pose(mujoco, t @ U.shift(*((a + z) / 2))), contype=1, conaffinity=0,
                                    group=GROUP_HIDDEN)
        out.append({"n": n, "part": i["part"], "mm": d, "hull": ratio, "cell": cell, "boxes": len(boxes),
                    "fill": float(np.prod(boxes[:, 1] - boxes[:, 0], axis=1).sum()) / vol})
    return out


def jaw_pads(spec, mujoco, p, group, mu) -> None:
    # In this scene only, the jaws meet the block by their pads, boxes fit to each jaw's own face where it meets the
    # block (see arm.grasp), and not by their hulls: the hull of the fixed jaw's mesh spans the wrist and stands
    # 6 mm into a block the jaw itself clears. The hulls still meet everything else. The block is type 2, the pads
    # take only type 2, and the jaws' hulls are type 4, which the block does not take. The pads grip at the stated
    # friction mu, theirs over the block's, the rest of the block's friction as it is, and their contact is as stiff
    # as the surfaces': at the default's softness the squeeze sinks the pads up to 1.7 mm into the block, and the push
    # runs 1.1 mm past the fixed jaw's margin
    # by name from the spec's own lists, as collide finds its parts
    blk = next(g for g in spec.geoms if g.name == "block")
    blk.contype = 2
    bodies = {b.name: b for b in spec.bodies}
    for body, pad in p["pads"].items():
        b = bodies["arm_" + body]
        for g in b.geoms:
            if g.meshname == pad["mesh"] and g.contype:
                g.contype = 4
        b.add_geom(name=f"pad_{body}", type=mujoco.mjtGeom.mjGEOM_BOX, size=pad["half"] / 1000.0,
                   **pose(mujoco, pad["t"]), contype=0, conaffinity=2, density=0.0, group=group,
                   friction=[mu, *list(blk.friction)[1:]], priority=1, solref=[2 * spec.option.timestep, 1.0])


def build() -> dict:
    import mujoco
    from sim.bench_scene import GROUP_FIXTURE, GROUP_HIDDEN, rest_data
    from sim.ucell import arm

    from cad.ke50.u_cell import line_values

    layout = json.loads(U.LAYOUT.read_text(encoding="utf-8"))
    cfg = layout["cell"]
    u = U.compose(layout)
    s, cell, w, spec, _ = U.bench_scene(u, chain=False)
    line_values(cfg, s["stop"]["motor_top_mm_s"], s["inputs"]["camera_fps"])
    names, drives = surfaces(spec, mujoco, u, w, GROUP_HIDDEN)
    links = chain(spec, mujoco, u, w, GROUP_FIXTURE, U.COLOURS["chain"])
    doc, solid = mount(spec, mujoco, w, GROUP_FIXTURE, U.COLOURS["printed"],
                       json.loads(PLACEMENT.read_text(encoding="utf-8")))
    blk = block(spec, mujoco, cfg, s, u, w, GROUP_FIXTURE, U.COLOURS["printed"])
    cams = cameras(spec, mujoco, cfg, s, u, w, GROUP_FIXTURE, U.COLOURS["metal"])
    # the arm's path is planned on the scene as drawn, for the block at the pick and at the validator's corners; then
    # the jaws get their pads and the U's parts within reach of any of the paths collide
    model = spec.compile()
    drawn = {"mj": mujoco, "model": model, "data": held(model, rest_data(model)), "cfg": cfg, "s": s, "u": u, "w": w}
    plans = arm.plans(drawn)
    walls = collide(spec, mujoco, u, w, arm.sweep(drawn, plans))
    jaw_pads(spec, mujoco, plans[0][2], GROUP_HIDDEN, cfg["block"]["jaw_friction"])
    model = spec.compile()
    for d in drives:
        j = model.joint(d["name"]).id
        d.update(qadr=int(model.jnt_qposadr[j]), dadr=int(model.jnt_dofadr[j]), body=int(model.jnt_bodyid[j]))
    links = [(int(model.body_mocapid[model.body(n).id]), st) for n, st in links]
    return {"mj": mujoco, "model": model, "data": held(model, rest_data(model)), "cfg": cfg, "s": s, "cell": cell,
            "u": u, "w": w, "placement": doc, "solid": solid, "surfaces": names, "drives": drives, "links": links,
            "block": blk, "cameras": cams, "walls": walls, "plans": plans}


def servos(model) -> list:
    return [model.jnt_qposadr[model.actuator_trnid[a, 0]] for a in range(model.nu)]


def held(model, data):
    # the arm's servos hold it where it stands: at build, the twin's calibrated rest, which rest_data poses and
    # nothing in the U cell overrides
    data.ctrl[:] = data.qpos[servos(model)]
    return data


class Line:
    # The chain's commanded speed and its phase, the mm it has carried, for one run: built when the run starts and
    # dropped when it ends. It ramps to the command at the stated rate. A command outside 0 to the motor's top
    # speed is refused, never clamped.
    def __init__(self, c):
        self.top = c["s"]["stop"]["motor_top_mm_s"]
        self.ramp = c["cfg"]["line"]["ramp_mm_s2"]
        self.target = self.speed = self.phase = 0.0

    def command(self, mm_s) -> None:
        if not 0.0 <= mm_s <= self.top:
            raise ValueError(f"a line speed of {mm_s} mm/s is outside 0 to the motor's top speed, {self.top:.2f} mm/s")
        self.target = float(mm_s)

    def step(self, dt) -> None:
        dv, gap = self.ramp * dt, self.target - self.speed
        self.speed = self.target if abs(gap) <= dv else self.speed + math.copysign(dv, gap)
        self.phase += self.speed * dt


def kick(c, mm_s) -> None:
    # every surface back at rest, moving at this line speed: qpos never integrates, or a surface would walk out
    # from under the block; qvel is what the contact solver reads as the surface's speed
    data = c["data"]
    for d in c["drives"]:
        data.qpos[d["qadr"]] = 0.0
        data.qvel[d["dadr"]] = d["gain"] * mm_s


def step(c, line) -> None:
    # the treadmill, then one physics step, in which MuJoCo's friction carries whatever rests on the surfaces
    line.step(c["model"].opt.timestep)
    kick(c, line.speed)
    c["mj"].mj_step(c["model"], c["data"])


def draw(c, phase) -> None:
    # the chain's links where the line's phase has carried them round the loop
    mujoco, data, u, w = c["mj"], c["data"], c["u"], c["w"]
    for k, s in c["links"]:
        t = w @ u["loop_frame"](s + phase)
        data.mocap_pos[k] = t[:3, 3] / 1000.0
        data.mocap_quat[k] = quat(mujoco, t[:3, :3])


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


def place_point(u, s) -> np.ndarray:
    # on the idler leg, straight across the U from the pick
    t = np.asarray(u["travel"], float)
    return U.at(u["segs"], s["stop"]["pick_mm"])[0] + U.cross2(t, u["segs"][-1][2] - u["drive_xy"]) * np.array(
        [-t[1], t[0]])


def aim(c, solver, base, q, face, seed=None, off=None) -> dict:
    # the twin's ticks for the gripper plumb over a block centred at q, a point in the cell frame in mm at the grip
    # site's height: the moving jaw closes square to one of the block's faces, face being any of them, whichever puts
    # the jaws across the reach, and the grip site sits off mm from the block's centre toward the fixed jaw, by
    # default on the face the jaw closes toward
    off = c["cfg"]["block_mm"] / 2 if off is None else off
    cr = base[:3, :3].T @ (q - base[:3, 3]) - solver.rig._origin * 1000.0
    chain = heading(base[:3, :3].T @ face)
    yaw = chain + 90.0 * round((heading(cr) + 90.0 - chain) / 90.0)
    a = math.radians(yaw)
    sol = solver.solve((cr[0] + off * math.cos(a), cr[1] + off * math.sin(a), cr[2]), seed_ticks=seed,
                       plumb_yaw_deg=yaw)
    if not sol.reachable:
        raise SystemExit(f"the solver cannot reach the block at {q[2]:.1f} mm: residual {sol.residual_mm:.2f} mm")
    return dict(sol.ticks)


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
    t = np.asarray(u["travel"], float)
    pick, along = U.at(u["segs"], s["stop"]["pick_mm"])
    place = place_point(u, s)

    def resting(xy, a, dz=0.0):
        return w @ U.shift(xy[0], xy[1], u["chain_top"] + b / 2 + dz) @ U.rot_z(heading(-a))

    def solve(xy, tdir, z, seed=None):
        q = (w @ np.r_[xy, u["floor"], 1.0])[:3]
        q[2] = z
        return aim(c, solver, base, q, w[:3, :3] @ np.r_[tdir, 0.0], seed)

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
    joints = servos(model)
    # home is the twin's calibrated rest, which rest_data poses: nothing in the U cell defines another
    held(model, data)
    home = data.qpos[joints].copy()
    line = Line(c)  # stopped: the treadmill holds every surface at rest
    adr = model.jnt_qposadr[model.joint("block").id]
    bid = model.body("block").id
    p0, z0 = data.qpos[adr:adr + 3].copy(), data.xmat[bid].reshape(3, 3)[:, 2].copy()
    hulls = sum(1 for g in range(model.ngeom) if owner[g].startswith("arm_") and model.geom_contype[g])
    out = {"move_mm": 0.0, "tilt_deg": 0.0, "sag_deg": 0.0, "on": 0, "other": Counter(), "hulls": hulls}
    for _ in range(round(SETTLE_S / model.opt.timestep)):
        step(c, line)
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


def fresh(c) -> dict:
    # the scene with state of its own for one run, the arm held at home
    from sim.bench_scene import rest_data

    return {**c, "data": held(c["model"], rest_data(c["model"]))}


def put(c, station, dz=0.0) -> None:
    # the block still, square to the chain on its centre line at this path station, resting on it, or dz mm above
    mujoco, model, data, u, w = c["mj"], c["model"], c["data"], c["u"], c["w"]
    xy, along = U.at(u["segs"], station)
    t = w @ U.shift(xy[0], xy[1], u["chain_top"] + c["cfg"]["block_mm"] / 2 + dz) @ U.rot_z(heading(-along))
    j = model.joint("block").id
    adr, dof = model.jnt_qposadr[j], model.jnt_dofadr[j]
    data.qpos[adr:adr + 3] = t[:3, 3] / 1000.0
    data.qpos[adr + 3:adr + 7] = quat(mujoco, t[:3, :3])
    data.qvel[dof:dof + 6] = 0.0
    mujoco.mj_forward(model, data)


def locate(u, xy) -> tuple:
    # the path station nearest xy, a point in the kit frame, and xy's offset from the path there, + to the left of
    # the path's own direction
    best, start = None, 0.0
    for seg in u["segs"]:
        length = U.seg_len(seg)
        if seg[0] == "line":
            d = (seg[2] - seg[1]) / length
            k = min(length, max(0.0, float((xy - seg[1]) @ d)))
            p = seg[1] + k * d
        else:
            _, o, r, a0, a1 = seg
            sgn, span = math.copysign(1.0, a1 - a0), abs(a1 - a0)
            a = (sgn * (math.atan2(xy[1] - o[1], xy[0] - o[0]) - a0)) % (2 * math.pi)
            a = min(a, span) if a - span < 2 * math.pi - a else 0.0
            k, a = r * a, a0 + sgn * a
            p, d = o + r * np.array([math.cos(a), math.sin(a)]), sgn * np.array([-math.sin(a), math.cos(a)])
        gap = float(np.linalg.norm(xy - p))
        if best is None or gap < best[0]:
            best = (gap, start + k, U.cross2(d, xy - p))
        start += length
    return best[1], best[2]


def start(c) -> tuple:
    # a ride's start: the block at rest on the chain, just past the place point by the validator's along-chain
    # offset; and the line's phase that carries it from there to the pick plus the ramp's stopping distance, where
    # the line is told to stop so the block comes to rest on the pick
    u, s, cfg = c["u"], c["s"], c["cfg"]
    v = cfg["line"]["speed_mm_s"]
    at = locate(u, place_point(u, s))[0] - cfg["offsets"]["along_mm"]
    put(c, at)
    return at, at - s["stop"]["pick_mm"] - v * v / (2 * cfg["line"]["ramp_mm_s2"])


def drive(c) -> dict:
    # cad/conveyor/sim_conveyor.py's proof of its drive, each part on fresh state. At the line's speed, each surface's
    # velocity at its middle, read back through its Jacobian, against the line's speed along the way the chain carries
    # there. Stopped, with the block lifted clear, one step leaves every surface still. With the block set down still
    # on each surface's middle and the line at speed for HOLD_S, one more step changes no surface's speed by HOLD.
    mujoco, model = c["mj"], c["model"]
    v = c["cfg"]["line"]["speed_mm_s"]
    r = fresh(c)
    data = r["data"]
    kick(r, v)
    mujoco.mj_kinematics(model, data)
    mujoco.mj_comPos(model, data)
    mujoco.mj_comVel(model, data)
    jac, err = np.zeros((3, model.nv)), {}
    for d in c["drives"]:
        mujoco.mj_jac(model, data, jac, None, d["point"], d["body"])
        err[d["name"]] = float(np.linalg.norm(jac @ data.qvel * 1000.0 - v * d["carry"])) / v
    r = fresh(c)
    put(r, c["s"]["stop"]["pick_mm"], 100.0)
    kick(r, 0.0)
    mujoco.mj_step(model, r["data"])
    still = max(abs(float(r["data"].qvel[d["dadr"]])) for d in c["drives"])
    hold = {}
    for d in c["drives"]:
        r = fresh(c)
        put(r, (d["from_mm"] + d["to_mm"]) / 2)
        for _ in range(round(HOLD_S / model.opt.timestep)):
            kick(r, v)
            mujoco.mj_step(model, r["data"])
        kick(r, v)
        mujoco.mj_step(model, r["data"])
        hold[d["name"]] = max(abs(float(r["data"].qvel[e["dadr"]]) / (e["gain"] * v) - 1.0) for e in c["drives"])
    return {"err": err, "still": still, "hold": hold}


def ride(c) -> dict:
    # A full ride on fresh state: from start(), the line at the study's speed until its phase says the block has
    # reached the pick plus the ramp's stopping distance, then told to stop, and REST_S more once it has. The line is
    # commanded from its own phase; the block's true pose only scores the ride, read after every step.
    mujoco, model = c["mj"], c["model"]
    r = fresh(c)
    data, u, b, dt = r["data"], c["u"], c["cfg"]["block_mm"], model.opt.timestep
    at, stop_at = start(r)
    line = Line(c)
    line.command(c["cfg"]["line"]["speed_mm_s"])
    bid, dof = model.body("block").id, model.jnt_dofadr[model.joint("block").id]
    to_kit = np.linalg.inv(c["w"])
    rows, told, still = [], None, 0
    while still < round(REST_S / dt):
        if line.target and line.phase >= stop_at:
            line.command(0.0)
            told = len(rows)
        step(r, line)
        p = to_kit @ np.r_[data.xpos[bid] * 1000.0, 1.0]
        st, off = locate(u, p[:2])
        stray = max(abs(abs(float(data.qpos[d["qadr"]])) * d["reach_mm"] - line.speed * dt) for d in c["drives"])
        rows.append((data.time, st, off, p[2] - u["chain_top"] - b / 2,
                     math.degrees(math.acos(min(1.0, float(data.xmat[bid][8])))), line.speed, line.target, stray))
        still += told is not None and line.speed == 0.0
    return {"rows": rows, "told": told, "from": at, "phase": line.phase,
            "rest_mm_s": float(np.linalg.norm(data.qvel[dof:dof + 3])) * 1000.0}


def advance(c, phases) -> dict:
    # Each link on the top run or the return, drawn at rest and then at each phase: it should have moved along the
    # path by the phase, toward the drive on top and away from it on the return, and stayed on the path. A link that
    # rounds the sprocket or the idler meanwhile isn't on the path, so it isn't counted.
    mujoco, model, u = c["mj"], c["model"], c["u"]
    r = fresh(c)
    data, to_kit, loop, l_xy = r["data"], np.linalg.inv(c["w"]), u["loop"], u["l_xy"]
    back = l_xy + math.pi * u["r_drive"]
    bodies = [int(np.flatnonzero(model.body_mocapid == k)[0]) for k, _ in c["links"]]

    def where():
        mujoco.mj_kinematics(model, data)
        return [locate(u, (to_kit @ np.r_[data.xpos[b] * 1000.0, 1.0])[:2]) for b in bodies]

    draw(r, 0.0)
    rest = where()
    out = {"links": 0, "along_mm": 0.0, "off_mm": 0.0}
    for ph in phases:
        draw(r, ph)
        for (k, s), (u0, _), (u1, off) in zip(c["links"], rest, where()):
            s0 = s % loop
            if s0 + ph < l_xy:
                sign = -1.0
            elif back <= s0 and s0 + ph < back + l_xy:
                sign = 1.0
            else:
                continue
            out["links"] += 1
            out["along_mm"] = max(out["along_mm"], abs(u1 - u0 - sign * ph))
            out["off_mm"] = max(out["off_mm"], abs(off))
    return out


def moving(c) -> list:
    # the moving chain's checks: the treadmill's drive, a full ride and its stop, the line's refusals, the links
    model = c["model"]
    v, ramp, dt = c["cfg"]["line"]["speed_mm_s"], c["cfg"]["line"]["ramp_mm_s2"], model.opt.timestep
    stop, b = c["s"]["stop"], c["cfg"]["block_mm"]
    d = drive(c)
    err, hold = max(d["err"].values()), max(d["hold"].values())
    out = [(f"treadmill: at the line's {v:g} mm/s each surface's speed at its middle, read through its Jacobian, is "
            f"off it by {err:.1e} (limit {DRIVE_ERR}); stopped and unloaded, one step leaves them at {d['still']:.1e} "
            f"(limit {STILL_QVEL}); under the block, one step changes their speed by {hold:.1e} (limit {HOLD})",
            err < DRIVE_ERR and d["still"] < STILL_QVEL and hold < HOLD)]
    r = ride(c)
    rows, h = r["rows"], b / math.sqrt(2)
    # A block off the line's speed by this share over the whole ride, the line stopped by its own phase, still comes
    # to rest inside the stop zone, half the zone's width from the pick. Each window has the line at speed and the
    # block's footprint on one surface alone, half its diagonal clear of either end.
    tol = stop["zone_mm"] / 2 / (r["from"] - stop["pick_mm"])
    for e in c["drives"]:
        win = [x for x in rows if x[5] == x[6] == v and e["from_mm"] + h <= x[1] <= e["to_mm"] - h]
        span = win[0][1] - win[-1][1] if len(win) > 1 else 0.0
        sp = span / (win[-1][0] - win[0][0]) if span else math.nan
        out.append((f"ride, {e['name']}: over {span:.0f} mm the block's speed along the path is {sp:.4f} mm/s, "
                    f"off the line's by {abs(sp - v) / v:.4%} (limit {tol:.2%}, half the stop zone over the ride)",
                    abs(sp - v) / v <= tol))
    # off the centre line by this, the block's footprint stays on the links at any yaw
    lat = (c["u"]["link"]["hi"][1] - c["u"]["link"]["lo"][1] - b * math.sqrt(2)) / 2
    off, dz = [x[2] for x in rows], [x[3] for x in rows]
    tilt, stray, end = max(x[4] for x in rows), max(x[7] for x in rows), rows[-1][1]
    out.append((f"ride: the block set {c['cfg']['offsets']['along_mm']:g} mm past the place point, at station "
                f"{r['from']:.1f} mm, rides both bends to {end:.2f} mm (stop zone {stop['zone_from_mm']:.1f} to "
                f"{stop['zone_to_mm']:.1f}); off the centre line {min(off):+.2f} to {max(off):+.2f} mm (limit "
                f"{lat:.2f}, its footprint on the links at any yaw), height {min(dz):+.3f} to {max(dz):+.3f} mm "
                f"(limit {MOVE_MM}), tilt up to {tilt:.3f} deg (limit {TILT_DEG}); each step the surfaces travel "
                f"within {stray:.1e} mm of the line's (limit {HOLD * v * dt:.1e}, {HOLD} of a step at speed)",
                stop["zone_from_mm"] <= end <= stop["zone_to_mm"] and max(map(abs, off)) <= lat
                and max(map(abs, dz)) <= MOVE_MM and tilt < TILT_DEG and stray <= HOLD * v * dt))
    # The friction carrying the block is a soft contact, the surfaces' (they take precedence): it closes a change of
    # the line's speed at a rate of 2 over its time constant, so the block trails each change by up to the line's
    # travel in half that constant, which for two steps is one step's. The study's zone has no margin past its exit.
    tau = float(model.geom_solref[model.geom(c["surfaces"][0]).id][0])
    coast, travel = v * v / (2 * ramp), rows[r["told"] - 1][1] - end
    out.append((f"stop: told to stop at speed, the block travels {travel:.3f} mm against the ramp's {coast:.3f} "
                f"(limit {v * tau / 2:.2f} mm either way, the line's travel in half the surfaces' {tau:g} s contact "
                f"time constant) and comes to rest at {r['rest_mm_s']:.1e} mm/s (limit {REST_MM_S})",
                abs(travel - coast) <= v * tau / 2 and r["rest_mm_s"] < REST_MM_S))
    line = Line(c)
    line.command(v)
    over, refused = math.nextafter(line.top, math.inf), 0
    for bad in (-v, over):
        try:
            line.command(bad)
        except ValueError:
            refused += 1
    out.append((f"line: commands of {-v:g} mm/s and {over!r}, just over the motor's top speed, {refused} of 2 refused; "
                f"the command stays {line.target:g} mm/s", refused == 2 and line.target == v))
    a = advance(c, [r["phase"] * k / 4 for k in range(1, 5)])
    out.append((f"links: {a['links']} drawn on the top run or the return, at phases up to the ride's "
                f"{r['phase']:.1f} mm, moved along the path by the phase within {a['along_mm']:.1e} mm and stayed "
                f"within {a['off_mm']:.1e} mm of it (limit {LINK_MM})",
                a["links"] > 0 and a["along_mm"] < LINK_MM and a["off_mm"] < LINK_MM))
    return out


def selftest() -> int:
    t0 = time.perf_counter()
    c = build()
    c["built_s"] = time.perf_counter() - t0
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
    # each fixed rig's body, post and boom, where the scene stands it, met by each of the arm's moving hulls: the
    # hull's body carried along their nearest points until they overlap by a millimetre, as a move meets a rig a step
    # at a time (set centre on centre, MuJoCo's narrowphase reports no contact). MuJoCo's own collision finds them
    # touching, so the validator's per-step contact check covers the rigs
    mujoco, model = c["mj"], c["model"]
    d = mujoco.MjData(model)
    d.qpos[:], d.mocap_pos[:], d.mocap_quat[:] = c["data"].qpos, c["data"].mocap_pos, c["data"].mocap_quat
    hulls = [h for h in range(model.ngeom) if model.body(model.geom_bodyid[h]).name.startswith("arm_")
             and model.geom_contype[h] and model.body_weldid[model.geom_bodyid[h]]]
    rigs = [model.geom(g).id for cam in c["cameras"].values() if not cam["rides"] for g in cam["geoms"]]
    hit, gap, ft = 0, math.inf, np.zeros(6)
    for h in hulls:
        b = model.geom_bodyid[h]
        keep = model.body_pos[b].copy()
        try:
            for g in rigs:
                model.body_pos[b] = keep
                mujoco.mj_kinematics(model, d)
                apart = mujoco.mj_geomDistance(model, d, g, h, 10.0, ft)
                gap = min(gap, apart)
                if apart > 0:
                    model.body_pos[b] = keep + (d.xmat[model.body_parentid[b]].reshape(3, 3).T
                                                @ (ft[:3] - ft[3:]) * (1.0 + 1e-3 / apart))
                mujoco.mj_kinematics(model, d)
                mujoco.mj_collision(model, d)
                pairs = set(zip(d.contact.geom1[:d.ncon].tolist(), d.contact.geom2[:d.ncon].tolist()))
                hit += (g, h) in pairs or (h, g) in pairs
        finally:
            model.body_pos[b] = keep
    checks.append((f"the fixed camera rigs are solids: each of their {len(rigs)} bodies, posts and booms, met 1 mm "
                   f"deep by each of the arm's {len(hulls)} moving hulls, touches it: {hit} of "
                   f"{len(rigs) * len(hulls)}; at rest the nearest is {gap * 1000.0:.0f} mm from the arm",
                   len(rigs) > 0 and hit == len(rigs) * len(hulls) and gap > 0))
    # placement.json made wrong in memory, one piece's mesh hash at a time: the mount refuses that piece, by name
    doc = json.loads(PLACEMENT.read_text(encoding="utf-8"))
    refused = []
    for name in doc["pieces"]:
        bad = json.loads(json.dumps(doc))
        bad["pieces"][name]["mesh_sha256"] = "0" * 64
        try:
            mount(mujoco.MjSpec(), mujoco, c["w"], 0, U.COLOURS["printed"], bad)
        except SystemExit as e:
            refused += [name] if f"mount piece {name}:" in str(e) else []
    checks.append((f"mount: a piece whose mesh does not match placement.json's hash is refused by name, "
                   f"{len(refused)} of {len(doc['pieces'])}: {', '.join(refused)}", refused == list(doc["pieces"])))
    floor = c["cfg"]["cameras"]["floor_px_per_cell"]
    for cam, moment, m in moments(c, cyc):
        checks.append((f"{cam} at {moment}: {m['px_cell']:.1f} px/cell (floor {floor:g}), "
                       f"{'decodes' if m['decoded'] else 'does NOT decode'} ID {blk['tag_id']}, tag "
                       f"{'in frame' if m['inside'] else 'OUT OF FRAME'}, hidden "
                       f"{dict(m['hidden']) or 'nowhere'} of its {m['tag_px']} px",
                       m["inside"] and m["px_cell"] >= floor and m["decoded"] and not m["hidden"]))
    checks += moving(c)
    from sim.ucell import arm

    checks += arm.checks(c)
    from sim.ucell import vision

    checks += vision.checks(c)
    from sim.ucell import cell

    checks += cell.checks(c)
    print(f"mount pieces that collide: {', '.join(c['solid'])}; the rest are drawn only")
    from cad.ke50.u_cell import NEAR_REACH_MM

    kinds = Counter((wl["part"], wl["hull"], wl["cell"], wl["boxes"], wl["fill"]) for wl in c["walls"])
    print(f"U parts that collide, those within the study's {NEAR_REACH_MM:g} mm of the arm's hulls along the paths "
          f"for the block at the pick and its {len(c['plans']) - 1} corners "
          f"({len(c['walls'])} of {sum(1 for i in c['u']['insts'] if i['role'] != 'chain')}, nearest "
          f"{min(wl['mm'] for wl in c['walls']):.1f} mm; hull is the convex hull's volume over the part's; boxes "
          f"fill it on a grid as coarse as its distance allows): " + "; ".join(
              f"{part} x{n}: " + (f"its hull, {r:.2f}" if not k else f"hull {r:.2f}, {k} boxes on {g:g} mm filling "
                                                                      f"{f:.3f}")
              for (part, r, g, k, f), n in sorted(kinds.items(), key=lambda x: str(x))) + "; the rest are drawn only; "
          f"the build took {c['built_s']:.1f} s")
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
    # The cell's loop, live: from the block at rest on the place point and the arm home, the cell's logic
    # (sim/ucell/cell.py) cycle after cycle, each transition printed; the cameras skip the occlusion passes, which
    # only the validator's numbers need. Paced to real time when the sim runs faster; the sim-to-wall ratio is
    # printed when the window closes
    import mujoco.viewer

    from sim.ucell import cell as C
    from sim.ucell import vision as V

    class Closed(Exception):
        pass

    c = build()
    cam = overview(c)
    model, dt = c["model"], c["model"].opt.timestep
    r = fresh(c)
    at = locate(c["u"], place_point(c["u"], c["s"]))[0]
    put(r, at)
    n = max(1, round(FRAME_S / dt))
    kit = V.tools(c)
    print(f"opening the MuJoCo viewer - the cell's loop from the block on the place point, {at:.0f} mm round the U "
          f"from the drive end; close the window to exit")
    with mujoco.viewer.launch_passive(model, r["data"]) as v:
        groups(v.opt)
        v.cam.lookat[:] = cam.lookat
        v.cam.azimuth, v.cam.elevation, v.cam.distance = cam.azimuth, cam.elevation, cam.distance
        steps, t0 = [0], time.perf_counter()

        def frame(cell):
            steps[0] += 1
            if steps[0] % n:
                return
            if not v.is_running():
                raise Closed
            draw(r, cell.line.phase)
            v.sync()
            time.sleep(max(0.0, cell.now() - (time.perf_counter() - t0)))

        cell = C.Cell(r, kit, np.random.default_rng(V.SEED), frame=frame, say=print)
        try:
            cell.run()
            cell.watch()
            while True:
                cell.tick()
        except Closed:
            pass
        finally:
            cell.eyes.close()
        wall = time.perf_counter() - t0
    print(f"{cell.now():.1f} s of sim in {wall:.1f} s wall: {cell.now() / wall:.2f} to 1")
    return 0


def validate() -> int:
    from sim.ucell import cell as C

    return C.validate(build(), int(sys.argv[2]) if len(sys.argv) > 2 else C.CYCLES)


def main() -> int:
    cmd = sys.argv[1] if len(sys.argv) > 1 else "selftest"
    run = {"selftest": selftest, "stills": stills, "view": view, "validate": validate}.get(cmd)
    if run is None:
        print("usage: uv run python -I sim/ucell/scene.py [selftest|stills|view|validate [cycles]]")
        return 2
    return run()


if __name__ == "__main__":
    sys.exit(main())
