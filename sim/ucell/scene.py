import json
import math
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
    return {"grams": grams, "material": blk["material"], "tag_id": blk["tag_id"], "sticker_mm": sticker}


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
    model = spec.compile()
    return {"mj": mujoco, "model": model, "data": rest_data(model), "cfg": cfg, "s": s, "cell": cell, "u": u,
            "w": w, "placement": doc, "solid": solid, "surfaces": names, "block": blk}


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
