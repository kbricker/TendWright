import dataclasses
import json
import math
import os
import re
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

LAYOUT = HERE / "u_layout.json"
STUDY = HERE / "u_cell.json"
BOM = HERE / "bom.json"
BOM_DOC = REPO / "docs" / "conveyor" / "ke50-bom-2026-12-06.md"
COUNTS = BOM_DOC.with_name("u-counts.json")
TAGS = ("have", "check", "buy")
FLIP = np.diag([-1.0, -1.0, 1.0, 1.0])
JOINT_TOL_MM = 5.0
TURN_DEG = {"KE-0012": 90.0, "KE-0013": 180.0}
MOTOR_SET = ("DC-MOTOR", "KE-0018", "KE-0019", "Flange clutch connector")
FASTENER = re.compile(r"screw|insert|nut|washer", re.I)
BEARING = re.compile(r"\b\d{4}(?:-2RS|ZZ)")
EXPECT_ORDER = ["KE-0002", "KE-0009", "KE-0012", "KE-0008", "KE-0013",
                "KE-0008", "KE-0008", "KE-0004"]
COLOURS = {"printed": [0.30, 0.50, 0.78, 1.0], "chain": [0.16, 0.16, 0.18, 1.0],
           "metal": [0.62, 0.63, 0.66, 1.0]}


def kit() -> Path:
    v = os.environ.get("KE50_KIT_DIR")
    if not v:
        raise SystemExit("KE50_KIT_DIR is not set: point it at the KE 50 kit folder")
    return Path(v)


def frame(pos, quat) -> np.ndarray:
    w, x, y, z = np.asarray(quat, float) / np.linalg.norm(quat)
    t = np.eye(4)
    t[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                 [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                 [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]
    t[:3, 3] = pos
    return t


def rot_z(deg: float) -> np.ndarray:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    t = np.eye(4)
    t[:2, :2] = [[c, -s], [s, c]]
    return t


def shift(x: float, y: float, z: float) -> np.ndarray:
    t = np.eye(4)
    t[:3, 3] = (x, y, z)
    return t


def inv(t: np.ndarray) -> np.ndarray:
    return np.linalg.inv(t)


def corners(bb) -> np.ndarray:
    return np.array([[x, y, z, 1.0] for x in (bb[0], bb[3])
                     for y in (bb[1], bb[4]) for z in (bb[2], bb[5])])


def centre(bb) -> np.ndarray:
    return np.array([(bb[0] + bb[3]) / 2, (bb[1] + bb[4]) / 2, (bb[2] + bb[5]) / 2])


def union(boxes) -> list:
    boxes = list(boxes)
    return [min(b[k] for b in boxes) for k in range(3)] + [max(b[k] for b in boxes) for k in range(3, 6)]


def cross2(a, b) -> float:
    return float(a[0] * b[1] - a[1] * b[0])


def head(seg: str) -> str:
    return seg.split(" ")[0].split("#")[0]


class Model:
    def __init__(self, tag: str):
        self.tag = tag
        doc = json.loads((kit() / "derived" / f"manifest-{tag}.json").read_text(encoding="utf-8"))
        self.parts = doc["parts"]
        self.groups = defaultdict(list)
        for inst in doc["instances"]:
            self.groups[inst["path"][1]].append(inst)

    def keys(self, name: str) -> list:
        return sorted(k for k in self.groups if head(k) == name)

    def key(self, name: str) -> str:
        ks = self.keys(name)
        if len(ks) != 1:
            raise SystemExit(f"{self.tag}: expected one {name}, found {ks}")
        return ks[0]

    def anchor(self, key: str) -> np.ndarray:
        inst = min(self.groups[key], key=lambda i: "/".join(i["path"][2:]))
        return frame(inst["pos"], inst["quat"])

    def find(self, key: str, name: str) -> list:
        hits = [i for i in self.groups[key]
                if head(i["path"][-1]) == name or name in self.parts[i["part"]]["name"]]
        if not hits:
            raise SystemExit(f"{self.tag}: no {name} under {key}")
        return hits


_VERTS = {}
_DIRS = np.array([[math.cos(a), math.sin(a)] for a in np.linspace(0.0, 2 * math.pi, 128, endpoint=False)])


def tris(model: Model, part: str) -> np.ndarray:
    raw = (kit() / "derived" / model.parts[part]["mesh"]).read_bytes()
    n = int.from_bytes(raw[80:84], "little")
    tri = np.frombuffer(raw, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]),
                        count=n, offset=84)
    return tri["v"].astype(float)


def verts(model: Model, part: str) -> np.ndarray:
    if part not in _VERTS:
        _VERTS[part] = np.unique(tris(model, part).reshape(-1, 3), axis=0)
    return _VERTS[part]


def grams(model: Model, part: str, density: float, prt: dict) -> float:
    t = tris(model, part)
    a, b, c = t[:, 0], t[:, 1], t[:, 2]
    vol = abs(float(np.einsum("ij,ij->i", a, np.cross(b, c)).sum())) / 6.0
    area = float(np.linalg.norm(np.cross(b - a, c - a), axis=1).sum()) / 2.0
    return print_grams(vol, area, density, prt)


def print_grams(vol: float, area: float, density: float, prt: dict) -> float:
    shell = min(vol, area * prt["wall_mm"])
    return density * (shell + prt["infill"] * (vol - shell)) / 1000.0


def outline(xy: np.ndarray) -> np.ndarray:
    idx = np.argmax(_DIRS @ xy.T, axis=1)
    keep = [idx[0]] + [k for a, k in zip(idx[:-1], idx[1:]) if k != a]
    if len(keep) > 1 and keep[-1] == keep[0]:
        keep.pop()
    return xy[keep]


def plan_path(start, heading, pivots, end):
    p = np.asarray(start, float)
    h = np.asarray(heading, float) / np.linalg.norm(heading)
    segs, sides = [], []
    for c, turn in pivots:
        c = np.asarray(c, float)[:2]
        d = cross2(h, c - p)
        side = 1.0 if d > 0 else -1.0
        tan = c - d * np.array([-h[1], h[0]])
        segs.append(("line", p, tan))
        a0 = math.atan2(tan[1] - c[1], tan[0] - c[0])
        a1 = a0 + side * math.radians(turn)
        segs.append(("arc", c, abs(d), a0, a1))
        p = c + abs(d) * np.array([math.cos(a1), math.sin(a1)])
        g = side * math.radians(turn)
        h = np.array([h[0] * math.cos(g) - h[1] * math.sin(g),
                      h[0] * math.sin(g) + h[1] * math.cos(g)])
        sides.append(side)
    e = np.asarray(end, float)[:2]
    segs.append(("line", p, p + float(np.dot(e - p, h)) * h))
    return segs, sides, cross2(h, e - p)


def seg_len(s) -> float:
    return float(np.linalg.norm(s[2] - s[1])) if s[0] == "line" else s[2] * abs(s[4] - s[3])


def path_len(segs) -> float:
    return sum(seg_len(s) for s in segs)


def at(segs, u: float):
    for n, s in enumerate(segs):
        length = seg_len(s)
        if length < 1e-9:
            continue
        if u <= length or n == len(segs) - 1:
            if s[0] == "line":
                d = (s[2] - s[1]) / length
                return s[1] + d * u, d
            _, c, r, a0, a1 = s
            sgn = math.copysign(1.0, a1 - a0)
            a = a0 + sgn * u / r
            return c + r * np.array([math.cos(a), math.sin(a)]), sgn * np.array([-math.sin(a), math.cos(a)])
        u -= length
    raise ValueError("empty path")


def dense(segs, step: float = 1.0):
    total = path_len(segs)
    us = np.arange(0.0, total + step, step)
    return us, np.array([at(segs, min(u, total))[0] for u in us])


def station(us, pts, xy) -> float:
    return float(us[np.argmin(np.sum((pts - np.asarray(xy, float)[None, :2]) ** 2, axis=1))])


def compose(layout: dict) -> dict:
    k63, k01 = Model(layout["reference"]), Model("KE-0001")
    drive, k9, bend, k13 = (k63.key(n) for n in ("KE-0002", "KE-0009", "KE-0012", "KE-0013"))
    idler, leg, box, sample = (k63.key(n) for n in ("KE-0004", "KE-0006", "KE-005", "KE-0011"))
    beams = k63.keys("KE-0008")
    A = k63.anchor

    spr = k63.find(drive, "KE-0015")[0]
    t_spr = frame(spr["pos"], spr["quat"])
    whl = k63.find(idler, "KE-0021")[0]
    pin = k63.find(sample, "DA022")[0]
    t_pin = frame(pin["pos"], pin["quat"])
    pin_mid = (t_pin @ np.append(centre(k63.parts[pin["part"]]["bbox_local"]), 1.0))[:3]
    hinge = k63.find(sample, "KE-0058")[0]
    body = min(k63.find(sample, "KE-0057"),
               key=lambda i: np.linalg.norm(np.subtract(i["pos"], hinge["pos"])))

    axle = t_spr[:2, 1] / np.linalg.norm(t_spr[:2, 1])
    travel = np.array([-axle[1], axle[0]])
    if np.dot(travel, t_spr[:2, 3] - pin_mid[:2]) < 0:
        travel = -travel
    drive_xy = pin_mid[:2] + np.dot(t_spr[:2, 3] - pin_mid[:2], travel) * travel
    sprocket_off = cross2(travel, t_spr[:2, 3] - pin_mid[:2])

    def pivot(model, key):
        return np.array(model.find(key, "KE-0031")[0]["pos"])

    segs63, sides63, _ = plan_path(drive_xy, -travel, [(pivot(k63, bend), TURN_DEG["KE-0012"]),
                                                       (pivot(k63, k13), TURN_DEG["KE-0013"])], whl["pos"])
    us, pts = dense(segs63)

    def span(key):
        s = [station(us, pts, (x, y)) for i in k63.groups[key]
             for x in (i["bbox"][0], i["bbox"][3]) for y in (i["bbox"][1], i["bbox"][4])]
        return min(s), max(s)

    modules = [drive, k9, bend, k13, idler] + beams
    spans = {k: span(k) for k in modules}
    starts = {k: a for k, (a, _) in spans.items()}
    starts[drive] = -math.inf
    order = sorted(modules, key=lambda k: starts[k])
    if [head(k) for k in order] != EXPECT_ORDER:
        raise SystemExit(f"{k63.tag} module order is {[head(k) for k in order]}, expected {EXPECT_ORDER}")
    mid_beam, ret_first, ret_second = order[3], order[5], order[6]

    def joins(insts, bb) -> bool:
        # loose screws and washers centred on a part's bounding box: the joint that part bolts on by
        c = centre(union(i["bbox"] for i in insts))
        return (all(FASTENER.search(k63.parts[i["part"]]["name"]) for i in insts)
                and all(bb[n] - 2 <= c[n] <= bb[n + 3] + 2 for n in range(3)))

    # KE-005, the battery box, and the screws and washers that join it to the drive leave the U (Kyle, 2026-12-15).
    # The drive, the bends and the idler reach into the straights beside them on their own connecting rods, and the
    # guide clamps each joint onto its rod with a guide rail bracket, a KE-0051 clamp or, on a bend's inner curve, its
    # KE-0064 or KE-0065: so what lies along one of those units is its own, at both its ends, and the rest belongs to
    # the straight it lies on (plan 1464)
    rodded = (drive, bend, k13, idler)
    owned, box_loose = defaultdict(list), []
    box_bb = union(i["bbox"] for i in k63.groups[box])
    for k, insts in k63.groups.items():
        if k in modules or k in (box, sample):
            continue
        c = centre(union(i["bbox"] for i in insts))
        if joins(insts, box_bb):
            box_loose.append(k)
            continue
        s = station(us, pts, c[:2])
        owner = next((m for m in rodded if spans[m][0] <= s <= spans[m][1]), None)
        if owner is None:
            owner = max((m for m in modules if starts[m] <= s + JOINT_TOL_MM), key=lambda m: starts[m])
        owned[owner].append(k)

    def members(key):
        return list(k63.groups[key]) + [i for g in owned[key] for i in k63.groups[g]]

    k9_01 = k01.key("KE-0009")
    to63 = A(k9) @ inv(k01.anchor(k9_01))
    drive_dev = float(np.abs(A(drive) - to63 @ k01.anchor(k01.key("KE-0002"))).max())
    idler01 = to63 @ k01.anchor(k01.key("KE-0004"))

    # the drive end stands on a second KE-0006 leg, as the idler end does (Kyle, 2026-12-15). The two ends' housings
    # are the same side plates, so the idler's leg, with the screws and washers at its fork, comes over by the move
    # that takes the idler's KE-0016 onto the drive's; that move must take its KE-0017 onto the drive's too
    def plate(key, name):
        hits = k63.find(key, name)
        if len(hits) != 1:
            raise SystemExit(f"{k63.tag}: {head(key)} has {len(hits)} {name}, expected one")
        return frame(hits[0]["pos"], hits[0]["quat"])

    if leg not in owned[idler]:
        raise SystemExit(f"{k63.tag}'s KE-0006 leg does not stand under its idler")
    fork = union(i["bbox"] for i in k63.find(leg, "KE-0027"))
    leg_loose = [g for g in owned[idler] if joins(k63.groups[g], fork)]
    x_stand = plate(drive, "KE-0016") @ inv(plate(idler, "KE-0016"))
    stand_dev = float(np.abs(x_stand @ plate(idler, "KE-0017") - plate(drive, "KE-0017")).max())
    if stand_dev > 0.05:
        raise SystemExit(f"the move that takes the idler's KE-0016 onto the drive's misses the drive's KE-0017 by "
                         f"{stand_dev:.3f}: the two housings differ, so the idler's leg can't stand under the drive")
    stand = list(k63.groups[leg]) + [i for g in leg_loose for i in k63.groups[g]]

    def local_dir(key):
        a = A(key)
        h = at(segs63, station(us, pts, a[:2, 3]))[1]
        return a[:3, :3].T @ np.array([h[0], h[1], 0.0])

    d_ab, d_bb, d_bb0 = local_dir(mid_beam), local_dir(ret_second), local_dir(ret_first)
    if np.dot(d_bb, d_bb0) < 0.99:
        raise SystemExit("the two return beams of KE-0063 are not placed the same way round")
    bb = k63.parts[k63.groups[mid_beam][0]["part"]]["bbox_local"]
    beam_turns = abs(bb[0] + bb[3]) <= 0.05 and abs(bb[1] + bb[4]) <= 0.05
    if np.dot(d_ab, d_bb) > 0.99:
        flip = np.eye(4)
    elif np.dot(d_ab, d_bb) < -0.99:
        if not beam_turns:
            raise SystemExit("KE-0008 is used both ways round in KE-0063 but is not symmetric about its origin")
        flip = FLIP
    else:
        raise SystemExit("KE-0008 beams in KE-0063 are not along the path")

    def canon(p, like):
        return p @ flip if like == "after_bend" else p

    n_drv = int(layout["straights"]["drive_beams"])
    n_mid = int(layout["straights"]["middle_beams"])
    n_mk9 = int(layout["straights"]["middle_insertions"])
    n_idl = int(layout["straights"]["idler_beams"])
    n_ik9 = int(layout["straights"]["idler_insertions"])
    if n_drv < 0 or any((n_b, n_k) != (0, 1) and (n_b < 1 or n_k != 0)
                        for n_b, n_k in ((n_mid, n_mk9), (n_idl, n_ik9))):
        raise SystemExit("the middle and idler straights each need beams or one KE-0009: "
                         "no assembled joint puts a bend or the idler onto a bend")
    ck = centre(union(i["bbox"] for i in k63.groups[k9]))
    turn_k9 = shift(ck[0], ck[1], 0.0) @ rot_z(180.0) @ shift(-ck[0], -ck[1], 0.0)
    if n_mk9 or n_ik9:
        def turned(b):
            return [2 * ck[0] - b[3], 2 * ck[1] - b[4], b[2], 2 * ck[0] - b[0], 2 * ck[1] - b[1], b[5]]
        if not beam_turns or not all(any(j["part"] == i["part"] and np.allclose(turned(i["bbox"]), j["bbox"], atol=0.05)
                                         for j in k63.groups[k9]) for i in k63.groups[k9]):
            raise SystemExit("KE-0009 or KE-0008 is not the same from either end, so a KE-0009's joint after a bend "
                             "can't be taken from KE-0063's beam-to-bend joint")

    def k9_after(x):
        return (canon(x @ A(mid_beam), "after_bend") @ FLIP @ inv(A(ret_second)) @ A(idler) @ inv(idler01)
                @ turn_k9)

    eye = np.eye(4)
    place = [(drive, eye, "drive"), (leg, x_stand, "stand"), (k9, eye, "insertion")]
    xd = eye
    if n_drv:
        p = idler01 @ inv(A(idler)) @ A(ret_second)
        for n in range(n_drv):
            p = p @ inv(A(ret_first)) @ A(ret_second)
            place.append((ret_second, p @ inv(A(ret_second)), f"drive beam {n + 1}"))
        xd = p @ inv(A(ret_second)) @ A(idler) @ inv(idler01)
    place.append((bend, xd, "bend 1"))
    if n_mk9:
        # KE-0063 joins its own KE-0009 straight to its bend, so bend 2 takes the KE-0009's placement as it is
        xb = k9_after(xd)
        place.append((k9, xb, "middle insertion"))
    else:
        p, like = xd @ A(mid_beam), "after_bend"
        place.append((mid_beam, xd, "middle beam 1"))
        for n in range(n_mid - 1):
            p, like = canon(p, like) @ inv(A(ret_first)) @ A(ret_second), "after_beam"
            place.append((ret_second, p @ inv(A(ret_second)), f"middle beam {n + 2}"))
        xb = canon(p, like) @ inv(A(ret_second)) @ A(idler) @ inv(idler01)
    place.append((bend, xb, "bend 2"))
    p, like = xb @ A(mid_beam), "after_bend"
    if n_ik9:
        xk = k9_after(xb)
        place.append((k9, xk, "idler insertion"))
        xi = xk @ idler01 @ inv(A(idler))
    else:
        place.append((mid_beam, xb, "idler beam 1"))
        for n in range(n_idl - 1):
            p, like = canon(p, like) @ inv(A(ret_first)) @ A(ret_second), "after_beam"
            place.append((ret_second, p @ inv(A(ret_second)), f"idler beam {n + 2}"))
        xi = canon(p, like) @ inv(A(ret_second))
    place.append((idler, xi, "idler"))

    piv_a = (xd @ np.append(pivot(k63, bend), 1.0))[:3]
    piv_b = (xb @ np.append(pivot(k63, bend), 1.0))[:3]
    t_whl = xi @ frame(whl["pos"], whl["quat"])
    segs, sides, idler_off = plan_path(drive_xy, -travel, [(piv_a, TURN_DEG["KE-0012"]),
                                                           (piv_b, TURN_DEG["KE-0012"])], t_whl[:2, 3])
    if sides[0] != sides[1]:
        raise SystemExit("the two bends do not turn the same way")

    # KE-0063 lays its idler end after beams. Joined to bend 2 by one KE-0009, as the drive end is joined to bend 1, the
    # idler end is the drive end mirrored, so it takes the drive end's loose parts mirrored in place of its own: the
    # guide rails and their sleeve, the brackets, and the KE-0051 clamps with their screws (plan 1464). It keeps its
    # leg. A half turn about the point midway between a part and its mirror image puts it there: the rails and clamps
    # are the same from either end, and the turned brackets land on KE-0063's own idler-end ones
    rf = 2 * np.outer(travel, travel) - np.eye(2)

    def mirror(insts):
        c = centre(union(i["bbox"] for i in insts))[:2]
        q = (c + segs[-1][2] + rf @ (c - drive_xy)) / 2
        return shift(q[0], q[1], 0.0) @ rot_z(180.0) @ shift(-q[0], -q[1], 0.0)

    mirrored = []
    if n_ik9:
        miss = float(np.linalg.norm(segs[-1][2] + rf @ (piv_a[:2] - drive_xy) - piv_b[:2]))
        if miss > 0.05:
            raise SystemExit(f"bend 2 is {miss:.3f} mm off bend 1's mirror image, so the idler end can't take the "
                             f"drive end's rails mirrored")
        owned[idler] = [g for g in owned[idler] if g == leg or g in leg_loose]
        mirrored = list(owned[drive])

    motor = [i for i in members(drive) if k63.parts[i["part"]]["name"].startswith(MOTOR_SET)]
    drive01 = k01.key("KE-0002")
    motor01 = [j for j in k01.groups[drive01] if k01.parts[j["part"]]["name"].startswith(MOTOR_SET)]
    if sorted(k63.parts[i["part"]]["name"] for i in motor) != sorted(k01.parts[j["part"]]["name"] for j in motor01):
        raise SystemExit("KE-0063's drive and KE-0001's don't hold the same motor set")
    x01 = A(drive) @ inv(k01.anchor(drive01))
    motor_dev = max(min(float(np.abs(frame(i["pos"], i["quat"]) - x01 @ frame(j["pos"], j["quat"])).max())
                        for j in motor01 if k01.parts[j["part"]]["name"] == k63.parts[i["part"]]["name"])
                    for i in motor)
    motor_c = centre(union(i["bbox"] for i in motor))
    axle3 = t_spr[:3, 1] / np.linalg.norm(t_spr[:3, 1])
    motor_out = axle3 if np.dot(motor_c - t_spr[:3, 3], axle3) > 0 else -axle3

    insts = []
    for ref, x, role in place:
        for i in (stand if role == "stand" else members(ref)):
            insts.append({"part": i["part"], "t": x @ frame(i["pos"], i["quat"]), "role": role, "path": i["path"]})
    for g in mirrored:
        x = mirror(k63.groups[g])
        insts += [{"part": i["part"], "t": x @ frame(i["pos"], i["quat"]), "role": "idler", "path": i["path"]}
                  for i in k63.groups[g]]

    omitted = list(k63.groups[box])

    r_drive = pin_mid[2] - t_spr[2, 3]
    r_idler = pin_mid[2] - t_whl[2, 3]
    l_xy = path_len(segs)
    loop = 2 * l_xy + math.pi * (r_drive + r_idler)
    pitch = float(layout["chain"]["pitch_mm"])
    n_links = round(loop / pitch)
    link_ref = {"pin": pin, "body": body, "hinge": hinge}
    chain_top = max(corners(k63.parts[body["part"]]["bbox_local"]) @ frame(body["pos"], body["quat"]).T, key=lambda c: c[2])[2]

    def loop_frame(s):
        s %= loop
        z_top = pin_mid[2]
        if s < l_xy:
            xy, h = at(segs, l_xy - s)
            pos, t, b = np.array([xy[0], xy[1], z_top]), np.array([-h[0], -h[1], 0.0]), np.array([0.0, 0.0, 1.0])
        elif s < l_xy + math.pi * r_drive:
            phi = (s - l_xy) / r_drive
            td = np.array([travel[0], travel[1], 0.0])
            c = np.array([drive_xy[0], drive_xy[1], t_spr[2, 3]])
            up = np.array([0.0, 0.0, 1.0])
            pos = c + r_drive * (math.sin(phi) * td + math.cos(phi) * up)
            t, b = math.cos(phi) * td - math.sin(phi) * up, math.sin(phi) * td + math.cos(phi) * up
        elif s < 2 * l_xy + math.pi * r_drive:
            xy, h = at(segs, s - l_xy - math.pi * r_drive)
            pos = np.array([xy[0], xy[1], t_spr[2, 3] - r_drive])
            t, b = np.array([h[0], h[1], 0.0]), np.array([0.0, 0.0, -1.0])
        else:
            phi = (s - 2 * l_xy - math.pi * r_drive) / r_idler
            end_xy, end_h = at(segs, l_xy)
            ui = np.array([end_h[0], end_h[1], 0.0])
            c = np.array([end_xy[0], end_xy[1], t_whl[2, 3]])
            up = np.array([0.0, 0.0, 1.0])
            pos = c + r_idler * (math.sin(phi) * ui - math.cos(phi) * up)
            t, b = math.cos(phi) * ui + math.sin(phi) * up, math.sin(phi) * ui - math.cos(phi) * up
        f = np.eye(4)
        f[:3, 0], f[:3, 1], f[:3, 2], f[:3, 3] = t, np.cross(b, t), b, pos
        return f

    u0 = station(us, pts, pin_mid[:2])
    s0 = l_xy - u0
    f0 = loop_frame(s0)
    if np.abs(f0[:3, 3] - pin_mid).max() > 0.05:
        raise SystemExit(f"the chain loop misses KE-0063's own sample link by {np.abs(f0[:3, 3] - pin_mid).max():.3f} mm")
    rel = {k: inv(f0) @ frame(v["pos"], v["quat"]) for k, v in link_ref.items()}
    spacing = loop / n_links
    for n in range(n_links):
        f = loop_frame(s0 + n * spacing)
        for k, v in link_ref.items():
            insts.append({"part": v["part"], "t": f @ rel[k], "role": "chain", "path": v["path"], "link": n,
                          "s": s0 + n * spacing, "rel": rel[k]})

    # a top-run link body in its loop frame: x along its travel, y across, z up from the pin axis
    link = corners(k63.parts[body["part"]]["bbox_local"]) @ rel["body"].T

    for i in insts:
        pts = verts(k63, i["part"]) @ i["t"][:3, :3].T + i["t"][:3, 3]
        i["lo"], i["hi"] = pts.min(axis=0), pts.max(axis=0)
        i["plan"] = outline(pts[:, :2])
    floor = min(float(i["lo"][2]) for i in insts)

    return {"k63": k63, "insts": insts, "omitted": omitted, "motor": {"centre": motor_c, "out": motor_out},
            "motor_dev": motor_dev, "drive_xy": drive_xy, "travel": travel, "floor": floor,
            "link": {"lo": link[:, :3].min(axis=0), "hi": link[:, :3].max(axis=0)}, "segs": segs,
            "chain_top": chain_top, "loop": loop, "n_links": n_links, "spacing": spacing,
            "l_xy": l_xy, "r_drive": r_drive, "r_idler": r_idler, "idler_off": idler_off, "loop_frame": loop_frame,
            "sprocket_off": sprocket_off, "drive_dev": drive_dev, "stand_dev": stand_dev, "pivots": (piv_a, piv_b),
            "place": [(head(r), role) for r, _, role in place], "sides63": sides63,
            "owned": {k: v for k, v in owned.items()}, "box_loose": box_loose, "leg_loose": leg_loose}


def centre_line(u: dict, along: float) -> np.ndarray:
    t = u["travel"]
    lat = cross2(t, u["segs"][-1][2] - u["drive_xy"])
    return u["drive_xy"] + along * t + lat / 2 * np.array([-t[1], t[0]])


def place(u: dict, x_mm: float, y_mm: float, yaw_deg: float, m1_along_mm: float) -> np.ndarray:
    # kit frame to bench: m1, on the U's centre line m1_along_mm along the travel from the drive axle, lands on
    # (x_mm, y_mm) with the U's feet on the desk, and the top run heads yaw_deg as it reaches the drive
    top_run = math.degrees(math.atan2(u["travel"][1], u["travel"][0]))
    m = centre_line(u, m1_along_mm)
    return shift(x_mm, y_mm, -u["floor"]) @ rot_z(yaw_deg - top_run) @ shift(-m[0], -m[1], 0.0)


def study() -> dict:
    return json.loads(STUDY.read_text(encoding="utf-8"))


def desk_transform(s: dict, u: dict) -> np.ndarray:
    # the study's placement, the only one: m1 on the pick line, where u_cell.py puts it
    d = s["desk"]
    mm = d["to_m"] * 1000.0
    return place(u, d["x"] * mm, d["y"] * mm, d["u_yaw_deg"], -s["stop"]["pick_mm"])


def on_mount(cell, s: dict):
    d = s["desk"]
    if d["units"] != cell.bench.units or d["to_m"] != cell.bench.to_m:
        raise SystemExit(f"the study placed the arm in {d['units']}, the bench is in {cell.bench.units}: "
                         "rerun cad/ke50/u_cell.py")
    a = d["arm"]
    return dataclasses.replace(cell, arm_x=a["x"], arm_y=a["y"], arm_yaw_deg=a["yaw_deg"])


def arm_pose(s: dict) -> tuple:
    a = s["desk"]["arm"]
    return a["x"], a["y"], a["yaw_deg"], a["rise"]


def dist_to_poly(p, poly) -> float:
    p = np.asarray(p, float)
    if len(poly) >= 3 and all(cross2(poly[(n + 1) % len(poly)] - poly[n], p - poly[n]) >= 0 for n in range(len(poly))):
        return 0.0
    best = math.inf
    for n in range(len(poly)):
        a, b = poly[n], poly[(n + 1) % len(poly)]
        ab = b - a
        f = 0.0 if not ab.any() else min(1.0, max(0.0, float(np.dot(p - a, ab) / np.dot(ab, ab))))
        best = min(best, float(np.linalg.norm(p - (a + f * ab))))
    return best


def fit(cell, u: dict, w: np.ndarray) -> dict:
    mm = cell.bench.to_m * 1000.0
    polys, bad, lo, hi, inside = [], 0.0, np.full(2, math.inf), np.full(2, -math.inf), math.inf
    solids = [(i["plan"], i["hi"][2]) for i in u["insts"]]
    top = 0.0
    own = rot_z(-math.degrees(math.atan2(u["travel"][1], u["travel"][0])))[:2, :2]
    own_lo, own_hi = np.full(2, math.inf), np.full(2, -math.inf)
    for plan, zmax in solids:
        o = plan @ own.T
        own_lo, own_hi = np.minimum(own_lo, o.min(axis=0)), np.maximum(own_hi, o.max(axis=0))
        xy = (np.c_[plan, np.zeros(len(plan)), np.ones(len(plan))] @ w.T)[:, :2]
        lo, hi = np.minimum(lo, xy.min(axis=0)), np.maximum(hi, xy.max(axis=0))
        edges = np.vstack([xy, (xy + np.roll(xy, -1, axis=0)) / 2])
        for x, y in edges:
            inside = min(inside, max(min(x - s.corners()[0] * mm, s.corners()[2] * mm - x,
                                         y - s.corners()[1] * mm, s.corners()[3] * mm - y)
                                     for s in cell.bench.surfaces))
            if not cell.bench.on_table(x / mm, y / mm):
                bad = max(bad, min(math.hypot(max(s.corners()[0] * mm - x, 0.0, x - s.corners()[2] * mm),
                                              max(s.corners()[1] * mm - y, 0.0, y - s.corners()[3] * mm))
                                   for s in cell.bench.surfaces))
        polys.append(xy)
        top = max(top, zmax - u["floor"])
    cams = []
    for cam in cell.cameras:
        if getattr(cam, "x", None) is not None and getattr(cam, "y", None) is not None:
            cams.append((cam.name, min(dist_to_poly(np.array([cam.x, cam.y]) * mm, poly) for poly in polys)))
    return {"off_table": bad, "inside": inside, "lo": lo, "hi": hi, "cams": cams, "top": top,
            "own": own_hi - own_lo}


def cell_frame(s: dict, u: dict, w: np.ndarray) -> np.ndarray:
    # u_layout.json's cell.cameras frame, to bench mm: origin on the desk under m1, +x the top run's travel at the
    # pick, +y from m1 toward the pick
    t = np.asarray(u["travel"], float)
    m1 = centre_line(u, -s["stop"]["pick_mm"])
    n = np.array([-t[1], t[0]])
    if n @ (at(u["segs"], s["stop"]["pick_mm"])[0] - m1) < 0:
        n = -n
    f = np.eye(4)
    f[:3, :3] = np.column_stack([np.r_[t, 0.0], np.r_[n, 0.0], [0.0, 0.0, 1.0]])
    f[:3, 3] = np.r_[m1, u["floor"]]
    return w @ f


def fixed_cameras(cfg: dict, s: dict, u: dict, w: np.ndarray) -> dict:
    f = cell_frame(s, u, w)
    return {n: {**c, "eye": (f @ np.r_[c["eye_mm"], 1.0])[:3], "aim": (f @ np.r_[c["aim_mm"], 1.0])[:3],
                "up": f[:3, :3] @ np.asarray(c["up"], float), "post": (f @ np.r_[c["post_mm"], 0.0, 1.0])[:3]}
            for n, c in cfg["cameras"].items() if isinstance(c, dict) and "post_mm" in c}


def bench_scene(u: dict, chain: bool = True):
    import mujoco
    from sim.bench_scene import GROUP_FIXTURE, Camera, build_spec, load_cell

    s = study()
    cell = on_mount(load_cell(), s)
    w = desk_transform(s, u)
    # the U cell's own cameras, not cell.json's: the scene draws them, and fit's keep-out measures their posts
    mm = cell.bench.to_m * 1000.0
    cams = fixed_cameras(json.loads(LAYOUT.read_text(encoding="utf-8"))["cell"], s, u, w)
    cell = dataclasses.replace(cell, cameras=tuple(
        Camera(name=n, z=float(c["eye"][2] / mm), x=float(c["post"][0] / mm), y=float(c["post"][1] / mm),
               notes=c["_why"]) for n, c in cams.items()))
    spec = build_spec(cell.bench, cell.shadows, (), arm_pose(s))
    k63 = u["k63"]
    meshes = {}
    tris = 0
    for n, i in enumerate(u["insts"]):
        if not chain and i["role"] == "chain":
            continue
        part = k63.parts[i["part"]]
        if i["part"] not in meshes:
            mesh = spec.add_mesh()
            mesh.name = f"ke50_{len(meshes)}"
            mesh.file = str(kit() / "derived" / part["mesh"])
            mesh.scale = [0.001, 0.001, 0.001]
            meshes[i["part"]] = mesh.name
        t = w @ i["t"]
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, np.ascontiguousarray(t[:3, :3]).reshape(9))
        kind = "chain" if i["role"] == "chain" else ("printed" if re.match(r"KE-\d", part["name"]) else "metal")
        spec.worldbody.add_geom(name=f"u_{n}", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=meshes[i["part"]],
                                pos=t[:3, 3] / 1000.0, quat=quat, rgba=COLOURS[kind],
                                contype=0, conaffinity=0, group=GROUP_FIXTURE)
        tris += part["triangles"]
    return s, cell, w, spec, tris


def scene_triangles(model) -> int:
    import mujoco
    from sim.bench_scene import GROUP_OVERHEAD
    return int(sum(model.mesh_facenum[model.geom_dataid[g]] for g in range(model.ngeom)
                   if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and model.geom_group[g] != GROUP_OVERHEAD))


def describe(name: str) -> dict:
    printed = re.match(r"(KE-\d+)", name)
    if printed:
        return {"item": printed.group(1), "kind": "printed"}
    std = re.search(r"ISO \d+", name) or re.search(r"DIN \d+(?:-\d+)?", name)
    std = std.group(0) if std else None
    size = re.search(r"M(\d+(?:\.\d+)?)\s*x\s*(\d+(?:\.\d+)?)(?:\s*x\s*(\d+(?:\.\d+)?))?", name)
    size = ("M" + "x".join(g for g in size.groups() if g)) if size else None
    code = re.search(r"\b([A-Z]{2}\d{3})\b", name)
    code = code.group(1) if code else None
    low = name.lower()
    if "heat-insert" in low:
        kind = "insert"
    elif "screw" in low:
        kind = "screw"
    elif "washer" in low:
        kind = "washer"
        nominal = re.search(re.escape(std) + r"\s*-\s*(?:([A-Z])\s*-\s*)?(\d+(?:\.\d+)?)", name) if std else None
        size = " ".join(g for g in nominal.groups() if g) if nominal else size
    elif "nut" in low:
        kind = "nut"
    elif BEARING.search(name):
        kind = "bearing"
    elif "pin" in low:
        kind = "pin"
    else:
        kind = "bought"
    if kind in ("screw", "washer", "nut", "insert") and (std or size):
        item = " ".join(x for x in (std, size) if x) + ("" if kind == "screw" else f" {kind}")
    elif kind == "bearing":
        item = BEARING.search(name).group(0)
    elif kind == "pin" and code:
        item = f"{code} pin"
    else:
        item = re.sub(r"(\s+v\d+)+$", "", name).strip()
    out = {"item": item, "kind": kind}
    if std:
        out["standard"] = std
    if size:
        out["size"] = size
    if code:
        out["kit_code"] = code
    return out


def counts(layout: dict, u: dict) -> dict:
    k63 = u["k63"]
    tally = Counter()
    info = {}

    def add(name, status, n=1):
        d = describe(name)
        key = (d["item"], status)
        tally[key] += n
        info[key] = d

    def add_all(insts, status):
        seen = set()
        for i in insts:
            n = next((n for n, s in enumerate(i["path"][1:-1], 1) if BEARING.search(s)), None)
            if n is None:
                add(k63.parts[i["part"]]["name"], status)
                continue
            key = (i.get("role"), tuple(i["path"][:n + 1]))
            if key not in seen:
                seen.add(key)
                add(i["path"][n], status)

    add_all(u["insts"], "in U")
    add_all(u["omitted"], "omitted")
    notes = {"omitted": "part of KE-005, omitted: the bench supply replaces its battery and switch, and a second "
                        "KE-0006 leg replaces it as the drive end's stand (Kyle, 2026-12-15)"}
    items = []
    for (item, status), n in sorted(tally.items(), key=lambda kv: (kv[0][1] != "in U", info[kv[0]]["kind"], kv[0][0])):
        row = dict(info[(item, status)], count=n, status=status)
        if status in notes:
            row["note"] = notes[status]
        items.append(row)
    items += [
        {"item": "Raspberry Pi Pico 2 W", "kind": "electronics", "count": 1, "status": "added"},
        {"item": "TB6612FNG motor driver (Adafruit 2448)", "kind": "electronics", "count": 1, "status": "added"},
        {"item": "bench supply set to 12 V (WANPTEK TPS-C3010)", "kind": "electronics", "count": 1, "status": "added"},
    ]
    return {"u": "Kyle's U from the KE 50 kit (cad/ke50/u_desk.py)",
            "layout": [f"{role}: {h}" for h, role in u["place"]],
            "chain": {"pitch_mm": layout["chain"]["pitch_mm"], "path_length_mm": round(u["loop"], 2),
                      "links": u["n_links"], "link": "1 KE-0057 + 1 KE-0058 + 1 DA022 pin"},
            "statuses": {"in U": "built into the U", "omitted": notes["omitted"],
                         "added": "runs the kit's motor in place of the battery and switch; not modelled"},
            "items": items}


def build():
    layout = json.loads(LAYOUT.read_text(encoding="utf-8"))
    u = compose(layout)
    s, cell, w, spec, u_tris = bench_scene(u)
    model = spec.compile()
    f = fit(cell, u, w)
    mm = cell.bench.to_m * 1000.0
    ext = f["hi"] - f["lo"]
    segs, d = u["segs"], s["desk"]
    ends = [(w @ np.r_[p, 0.0, 1.0])[:2] / mm for p in (u["drive_xy"], segs[-1][2])]
    print(f"U layout: {' / '.join(f'{role} {h}' for h, role in u['place'])}")
    off = seg_len(segs[-1]) - seg_len(segs[0])
    lineup = ("the ends line up" if abs(off) < 0.05 else f"the {'idler' if off > 0 else 'drive'} end sits "
            f"{abs(off):.1f} mm further out than the {'drive' if off > 0 else 'idler'} end")
    print(f"legs: drive straight {seg_len(segs[0]):.1f} mm, idler straight {seg_len(segs[-1]):.1f} mm, so {lineup}; "
          f"base straight {seg_len(segs[2]):.1f} mm")
    print(f"pose, from the study: top run heading {d['u_yaw_deg']:+.2f} deg; m1 on the U's centre line, "
          f"{s['stop']['pick_mm']:.1f} mm in from the drive axle, at ({d['x']:.2f}, {d['y']:.2f}) {d['units']} and "
          f"{s['mount']['m1_above_desk_mm']:.1f} mm above the desk; drive axle at ({ends[0][0]:.2f}, "
          f"{ends[0][1]:.2f}), idler axle at ({ends[1][0]:.2f}, {ends[1][1]:.2f}) {cell.bench.units}")
    print(f"joint checks: drive-to-KE-0009 KE-0001 vs KE-0063 {u['drive_dev']:.4f}; stand KE-0006 the idler's leg, moved "
          f"as its KE-0016 onto the drive's, which takes its KE-0017 onto the drive's to {u['stand_dev']:.4f}; "
          f"motor set on the drive KE-0001 vs KE-0063 {u['motor_dev']:.4f}; "
          f"sprocket off the chain line "
          f"{u['sprocket_off']:.3f} mm; idler off the U's last line {u['idler_off']:.3f} mm")
    print(f"footprint {f['own'][0]:.0f} mm along the legs x {f['own'][1]:.0f} mm across; on the bench it covers "
          f"{ext[0]:.0f} x {ext[1]:.0f} mm (x {f['lo'][0] / mm:.2f}..{f['hi'][0] / mm:.2f}, "
          f"y {f['lo'][1] / mm:.2f}..{f['hi'][1] / mm:.2f} {cell.bench.units}); top {f['top']:.1f} mm above the desk")
    print(f"chain: path {u['loop']:.1f} mm (two runs of {u['l_xy']:.1f}, sprocket and idler pitch radii "
          f"{u['r_drive']:.2f} / {u['r_idler']:.2f}) = {u['loop'] / layout['chain']['pitch_mm']:.2f} pitches "
          f"-> {u['n_links']} links at {u['spacing']:.3f} mm; chain top {u['chain_top'] - u['floor']:.2f} mm above "
          f"the U's feet")
    nominal = [r for r in s["margins"] if r["along_mm"] == r["across_mm"] == r["yaw_deg"] == 0.0]
    print(f"reach, from the study (cad/ke50/u_cell.py): gripper plumb, worst margin {s['mount']['worst_margin_mm']:.1f} mm "
          f"over the block's offsets; nominal out/in "
          + ", ".join(f"{r['end']} {r['stage']} {r['out_mm']:.1f}/{r['in_mm']:.1f}" for r in nominal) + " mm")
    print(f"fit: {'inside the desk edges by at least %.1f mm' % f['inside'] if f['off_table'] == 0 else 'OFF THE DESK by up to %.1f mm' % f['off_table']}; "
          + ", ".join(f"camera {n} {d:.1f} mm (keep-out {layout['clearance']['camera_keepout_mm']:.0f})" for n, d in f["cams"]))
    print(f"U triangles rendered {u_tris:,}; scene triangles drawn "
          f"{scene_triangles(model):,} (arm collision hulls, hidden by default, not counted)")


def bom():
    spec = json.loads(BOM.read_text(encoding="utf-8"))
    layout = json.loads(LAYOUT.read_text(encoding="utf-8"))
    u = compose(layout)
    uc = counts(layout, u)
    rows = uc["items"]
    entry = {k: {"name": v[0], "material": v[1]} for k, v in spec["printed"].items()} | spec["bought"]
    named = {r["item"] for r in rows}
    if named != set(entry):
        raise SystemExit(f"bom.json is out of step with the U's counts: no entry for {sorted(named - set(entry))}, "
                         f"no row for {sorted(set(entry) - named)}")
    mats, prt = spec["materials"], spec["print"]
    need = [r for r in rows if r["status"] != "omitted"]
    gone = [r for r in rows if r["status"] == "omitted"]
    printed = sorted((r for r in need if r["kind"] == "printed"), key=lambda r: r["item"])
    bought = [r for r in need if r["kind"] != "printed"]
    k63 = u["k63"]
    mesh = {}
    for pid, p in k63.parts.items():
        m = re.match(r"KE-\d+", p["name"])
        if m:
            mesh.setdefault(m.group(0), pid)
    fil = {}
    for r in printed:
        mat = entry[r["item"]]["material"]
        f = fil.setdefault(mat, {"numbers": 0, "parts": 0, "g": 0.0})
        f["numbers"] += 1
        f["parts"] += r["count"]
        f["g"] += r["count"] * grams(k63, mesh[r["item"]], mats[mat]["density_g_cm3"], prt)

    def tag(r):
        if r["kind"] == "printed":
            return mats[entry[r["item"]]["material"]]["tag"]
        return entry[r["item"]]["tag"]

    def note(r):
        return entry[r["item"]].get("note", "").replace("{count}", str(r["count"]))

    def label(r):
        e = entry[r["item"]]
        return f"{r['item']}, {e['name']}" if r["kind"] == "printed" else e.get("name", r["item"])

    def cite(recs):
        return "<br>".join(f"`{x}`" for x in recs) if recs else "none"

    def qty(r):
        pack = entry[r["item"]].get("pack")
        n = math.ceil(r["count"] / pack) if pack else 0
        return f"{r['count']} ({n} pack{'s' if n > 1 else ''} of {pack})" if pack else str(r["count"])

    def ours(item):
        n = sum(r["count"] for r in need if r["item"] == item)
        off = sum(r["count"] for r in gone if r["item"] == item)
        return f"{n}" + (f" (+{off} omitted)" if off else "")

    groups = {"Printed part numbers": [tag(r) for r in printed],
              "Filament": [mats[m]["tag"] for m in fil],
              "Bought items": [tag(r) for r in bought]}
    groups["All rows"] = [t for v in groups.values() for t in v]
    ch = uc["chain"]
    path_mm, pitch_mm = ch["path_length_mm"], ch["pitch_mm"]
    extra = ch["links"] * pitch_mm - path_mm
    beams = sum("beam" in s for s in uc["layout"])
    bends = sum(s.startswith("bend") for s in uc["layout"])
    k9s = sum("insertion" in s for s in uc["layout"])
    out = [
        "# KE 50 U conveyor: bill of materials, 2026-12-06",
        "",
        "Generated by `uv run python -I cad/ke50/u_desk.py bom`, with `KE50_KIT_DIR` set. That one command counts "
        "the U's parts from `cad/ke50/u_layout.json` and the kit's models, with the same code `build` uses, writes "
        "the counts beside this doc as `u-counts.json`, and takes the tags and records from `cad/ke50/bom.json`. "
        "Don't edit either file by hand: change bom.json or the U, then run the command again.",
        "",
        "## Changes",
        "",
        *(f"- {c}" for c in spec["changes"]),
        "",
        "## Summary",
        "",
        f"- **Printed:** {sum(r['count'] for r in printed)} kit parts in {len(printed)} part numbers, about "
        f"{sum(f['g'] for f in fil.values()) / 1000:.1f} kg of filament (estimate).",
        f"- **Bought:** {len(bought)} line items, {sum(r['count'] for r in bought)} pieces.",
        f"- **Chain:** {ch['links']} links at {pitch_mm:g} mm pitch; each link is {ch['link']}.",
        f"- **Chain length:** the loop's path is {path_mm:.2f} mm, {path_mm / pitch_mm:.2f} pitches, rounded to the "
        f"nearest whole link: {ch['links']} links make {ch['links'] * pitch_mm:.0f} mm of chain, {abs(extra):.2f} mm "
        f"{'longer' if extra >= 0 else 'shorter'} than the path. The model spaces them {path_mm / ch['links']:.2f} mm "
        f"apart to close the loop. Neither the guide nor the idler's model says what takes up the {abs(extra):.2f} mm: "
        "the guide leaves fitting the chain to a video (p. 26), and the idler's wheel sits in round bores, with no "
        "slot or tensioner.",
        f"- **Omitted:** {len(gone)} rows of the kit that the U doesn't need.",
        "- **Tags:** have is on hand, and its record is cited; check is on hand, but the spec or the quantity isn't "
        "confirmed; buy is not on hand. The buy rows are the order list for Kyle's OK, and nothing is ordered.",
        "",
        "| Material | Part numbers | Parts | Filament, g (estimate) | Tag |",
        "|---|---:|---:|---:|---|",
        *(f"| {m} | {f['numbers']} | {f['parts']} | {f['g']:,.0f} | {mats[m]['tag']} |" for m, f in fil.items()),
        "",
        "| Rows | Have | Check | Buy |",
        "|---|---:|---:|---:|",
        *(f"| {g} | " + " | ".join(str(v.count(t)) for t in TAGS) + " |" for g, v in groups.items()),
        "",
        "## Bought items",
    ]
    for t, title in (("buy", "Buy: the order list"), ("check", "Check before building"), ("have", "Have")):
        rs = sorted((r for r in bought if tag(r) == t), key=lambda r: (-r["count"], r["item"]))
        out += ["", f"### {title}", "", "| Item | Qty | Order by | Record | Note |", "|---|---|---|---|---|"]
        out += [f"| {label(r)} | {qty(r)} | {entry[r['item']].get('spec', '')} | "
                f"{cite(entry[r['item']].get('record', []))} | {note(r)} |" for r in rs]
    out += ["", "## Printed parts", "", "| Part | Looks like | Material | Count | Tag |", "|---|---|---|---:|---|"]
    out += [f"| {r['item']} | {entry[r['item']]['name']} | {entry[r['item']]['material']} | {r['count']} | {tag(r)} |"
            for r in printed]
    out += ["", "## Filament (estimate)", "",
            f"Each part's volume and surface area come from its mesh. The estimate prints {prt['wall_mm']:g} mm of "
            f"walls and {prt['infill']:.0%} infill inside them, and allows nothing for supports, brims, purges or "
            "failed prints.",
            "", "| Material | Parts | Filament, g (estimate) | Density, g/cm³ | Tag | Record | Note |",
            "|---|---:|---:|---:|---|---|---|"]
    out += [f"| {m} | {f['parts']} | {f['g']:,.0f} | {mats[m]['density_g_cm3']} | {mats[m]['tag']} | "
            f"{cite(mats[m]['record'])} | {mats[m]['note']} |" for m, f in fil.items()]
    out += ["", "## Omitted", "", "Not needed, so not tagged.", "",
            "| Item | Qty | Status | Why |", "|---|---:|---|---|"]
    out += [f"| {label(r)} | {r['count']} | {r['status']} | {r.get('note', '')} |" for r in gone]
    out += ["", "## The designer's lists against ours", "",
            f"His numbers are from his build guide (pages given) and the base kit's page. The U has {bends} 90° bends, "
            f"{beams} beam{'s' if beams != 1 else ''} and {k9s} KE-0009 insertion section{'s' if k9s != 1 else ''}, "
            "so where his layouts differ the reason is given.",
            "", "| Item | Ours | His lists | Why |", "|---|---|---|---|"]
    out += [f"| {d['label']} | {' / '.join(ours(i) for i in d['items']) or 'not in the model'} | {d['his']} | "
            f"{d['why']} |" for d in spec["designer"]]
    BOM_DOC.write_text("\n".join(out) + "\n", encoding="utf-8")
    COUNTS.write_text(json.dumps(uc, indent=1) + "\n", encoding="utf-8")
    print(f"wrote {BOM_DOC.relative_to(REPO).as_posix()} and {COUNTS.relative_to(REPO).as_posix()}")
    for m, f in fil.items():
        print(f"  {m}: {f['parts']} parts in {f['numbers']} numbers, about {f['g']:,.0f} g")
    for g, v in groups.items():
        print(f"  {g}: " + ", ".join(f"{v.count(t)} {t}" for t in TAGS))


def main() -> int:
    cmd = sys.argv[1] if len(sys.argv) > 1 else "build"
    if cmd == "build":
        build()
    elif cmd == "bom":
        bom()
    else:
        print("usage: uv run python -I cad/ke50/u_desk.py [build|bom]")
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
