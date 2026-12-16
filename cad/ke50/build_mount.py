# KE 50 U cell: the cross member and the arm's foot (Hive plan 1480)
#
# Run with KE50_KIT_DIR set to the KE 50 kit folder:
#   "%LOCALAPPDATA%/Programs/FreeCAD 1.1/bin/freecadcmd.exe" cad/ke50/build_mount.py
#
# Reads the reach study (u_cell.json), the U as u_desk.py composes it from the kit, and the SO-101
# model the twin loads. Writes mount/*.FCStd, *.step and *.stl in print pose, mount/placement.json
# (where each piece sits) and mount/build.log. freecadcmd swallows stdout: if a run produces
# nothing, read build.log first. The kit's files are read at build time; nothing taken from them
# is written out.
#
# FreeCAD traps (cad/conveyor/build_parts.py): copy() before transformShape(); freecadcmd never
# runs a __main__ guard; STLs are written with Mesh.Mesh(shape.tessellate(TESS)).write().
#
# Frames, all millimetres:
#   L     the cell's own: origin on the desk under m1, X along the top run's travel, Y that turned
#         90 degrees counter-clockwise, Z up. Every piece is built here.
#   base  the SO-101 model's base body, as sim/twin.py loads it.
#   kit   KE-0063's, the frame u_desk.compose places the U in and u_cell.py measures in.

import os
import re
import sys
import json
import hashlib
import math
import traceback
import xml.etree.ElementTree as ET

import numpy as np
import FreeCAD
import Part
import Mesh
from FreeCAD import Vector, Matrix

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
OUT = os.path.join(HERE, "mount")
LOG = os.path.join(OUT, "build.log")

os.makedirs(OUT, exist_ok=True)
_log = open(LOG, "w")

if REPO not in sys.path:
    sys.path.insert(0, REPO)
from cad.ke50 import u_desk as U  # noqa: E402


def step(msg):
    _log.write(msg + "\n")
    _log.flush()


def require(cond, msg):
    if not cond:
        step("FAIL: " + msg)
        raise RuntimeError(msg)


# ---------------------------------------------------------------- parameters
# Kyle's A1 and the print rules in Hive spec-design-for-print.
BED             = 256.0   # A1 build cube
BED_MARGIN      = 6.0     # every piece stays this far inside it
EDGE_R          = 1.0     # round on edges that face up in print pose and mate with nothing
CORNER_R        = 2.0     # outside vertical corners that mate with nothing
M3_TAP          = 2.75    # self-tap holes: the bolt cuts its own thread
M4_TAP          = 3.65
M3_CLEAR        = 3.4
M4_CLEAR        = 4.3
M3_HEAD_D       = 6.0     # DIN 912 head counterbores
M3_HEAD_H       = 3.0
M4_HEAD_D       = 7.5
LEAD_IN_D       = 4.1     # a self-tap hole that opens on the bed face gets this cone
LEAD_IN_H       = 1.0
M4_TAP_PAST     = 2.0     # a self-tap hole runs this far past the bolt's tip
M3_TAP_PAST     = 1.0
MIN_GRIP_M4     = 6.0     # thread a self-tapped M4 wants in PETG, 1.5 diameters
MIN_FLOOR       = 1.5     # solid left under a blind hole or a counterbore

# PETG on the preset (4 walls, 20% gyroid), for the stiffness and mass estimates.
E_PETG          = 2000.0  # MPa, PETG's tensile modulus; printed parts run a little lower
RHO_PETG        = 1.27e-3 # g/mm^3
SKIN            = 1.5     # solid shell under every face: 4 walls are about 1.7 mm, 5 top layers 1.0
INFILL          = 0.20
G               = 9.81

# Cross member: a flat bar along the pick line, in place of the legs' front feet.
FOOT_REACH      = 40.0    # it replaces the feet within this of the pick line
BAR_SIDE        = 6.0     # bar edge past a foot's outline, across the bar
BAR_END         = 6.0     # and past the outermost feet, along it
# The idler side's holes are slots this far either way along the bar. The drive side's round
# holes fix the bar to the leg the pick is on, so a bar printed a little long or short still
# meets the idler's inserts.
SLOT            = 1.5
SPLICE_T        = 6.0     # joining plate on top of the bar, over each butt joint
SPLICE_HOLE     = 12.0    # bolt to the joint, along the bar
SPLICE_END      = 6.0     # bolt to the plate's end
SPLICE_SIDE     = 8.0     # bolt to the bar's side
SPLICE_GAP      = 2.0     # plate to a leg's base
JOINT_CLEAR     = 1.0     # a joint line stays this far outside the foot
SPLICE_ROOM     = 5.0     # a U part this far above the plate doesn't limit where a joint goes
NEAR            = 1.0     # U parts whose boxes come this close to a piece are tested against it
M3_LEN          = 10.0    # ISO 4762 M3x10, plate into bar

# Tower and top block, laid out in the arm base's frame.
WALL            = 3.5     # the tower's tube; 4 walls a side on the preset print it solid
CLAMP_LEDGE     = 20.0    # the top block overhangs the tube at the back by this, room for a
                          # clamp's jaw, the way the arm is clamped at the table edge today
COL_SIDE        = 10.0    # and at the sides
COL_MIN         = 30.0    # shortest tube side considered
BOSS_R          = 5.0     # bolt bosses at the middle of each tube wall
BOSS_IN         = 6.0     # boss centre in from the tube's outside face
DECK_MARGIN     = 2.0     # top block outline past the arm base's own
DECK_SEAT       = 8.0     # top-block bolt heads sit this far above its underside
DECK_BOLT       = 16.0    # ISO 4762 M4x16, top block into the tower
BOLT_GAP        = 10.0    # a top-block bolt keeps this far from an arm screw
DIN7991_L       = (8, 10, 12, 16, 20, 25, 30, 35, 40)   # stock M4 countersunk lengths
HOLE_R          = (1.9, 2.7)  # the arm base's M4 holes, as modelled
HOLE_SLICE      = (3.0, 12.0) # the base is sliced this far above its underside to find them: a hole
                              # is one round loop, the same at both heights
REAR_BAND       = 5.0     # the base's back edge, swept back to its rearmost point

# The foot holds the centre of mass of arm, tube and top block over it in every pose, so the arm
# can't rock the tower even before the legs hold the bar down. The foot's own weight is left out
# while sizing it; the log reports the margin with it in, which is the real one.
FOOT_MARGIN     = 5.0     # past the tube and past every centre-of-mass point; 10 leaves no room
                          # for the drive side's joint between the foot and the drive end's leg
J_STEP_DEG      = (10.0, 10.0, 10.0, 15.0)  # pose grid over j1..j4; j5 and the jaw stay at 0

TESS = 0.04


# ---------------------------------------------------------------- helpers
def fc(T):
    m = Matrix()
    m.A11, m.A12, m.A13, m.A14 = (float(v) for v in T[0])
    m.A21, m.A22, m.A23, m.A24 = (float(v) for v in T[1])
    m.A31, m.A32, m.A33, m.A34 = (float(v) for v in T[2])
    return m


def moved(shape, T):
    out = shape.copy()
    out.transformShape(fc(T))
    return out


def xy_of(T, pts):
    pts = np.asarray(pts, float)
    return pts @ T[:2, :2].T + T[:2, 3]


def poly_face(pts):
    vs = [Vector(float(x), float(y), 0.0) for x, y in pts]
    return Part.Face(Part.makePolygon(vs + [vs[0]]))


def grown(pts, d):
    faces = poly_face(pts).makeOffset2D(d).Faces
    require(len(faces) == 1, "an outline grew into %d faces" % len(faces))
    return faces[0]


def joint_grid(lo, hi, deg):
    s = math.radians(deg)
    return np.unique(np.r_[np.arange(0.0, lo, -s), np.arange(0.0, hi, s), lo, hi])


def hull2(pts):
    p = np.unique(np.round(np.asarray(pts, float), 6), axis=0)

    def half(seq):
        out = []
        for q in seq:
            while len(out) >= 2 and U.cross2(out[-1] - out[-2], q - out[-2]) <= 0:
                out.pop()
            out.append(q)
        return out

    lo, hi = half(p), half(p[::-1])
    return np.array(lo[:-1] + hi[:-1])


def thin(poly, tol):
    # Drops hull vertices that sit within tol of the chord past them: a mesh's round corners
    # give hundreds, and the outline is offset outward by more than tol afterwards anyway.
    p = list(poly)
    changed = True
    while changed and len(p) > 3:
        changed = False
        for i in range(len(p)):
            a, b, c = p[i - 1], p[i], p[(i + 1) % len(p)]
            ac = c - a
            if abs(U.cross2(ac, b - a)) / max(np.linalg.norm(ac), 1e-12) < tol:
                del p[i]
                changed = True
                break
    return np.array(p)


def span_at(poly, x):
    ys = []
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        if (a[0] - x) * (b[0] - x) <= 0 and a[0] != b[0]:
            ys.append(a[1] + (x - a[0]) * (b[1] - a[1]) / (b[0] - a[0]))
    return min(ys), max(ys)


def stl_tris(path):
    raw = open(path, "rb").read()
    n = int.from_bytes(raw[80:84], "little")
    require(len(raw) == 84 + 50 * n, "%s is not a binary STL" % path)
    t = np.frombuffer(raw, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]),
                      count=n, offset=84)
    return t["v"].astype(float)


def slice_loops(tri, z):
    d = tri[:, :, 2] - z
    hits, pts = [], []
    for a, b in ((0, 1), (1, 2), (2, 0)):
        da, db = d[:, a], d[:, b]
        hit = (da < 0) != (db < 0)
        f = np.where(hit, da / np.where(hit, da - db, 1.0), 0.0)
        hits.append(hit)
        pts.append(tri[:, a, :2] + f[:, None] * (tri[:, b, :2] - tri[:, a, :2]))
    hits, pts = np.stack(hits, 1), np.stack(pts, 1)
    sel = hits.sum(1) == 2
    segs = pts[sel][hits[sel]].reshape(-1, 2, 2)
    adj = {}
    for a, b in segs:
        ka, kb = (round(float(a[0]), 4), round(float(a[1]), 4)), (round(float(b[0]), 4), round(float(b[1]), 4))
        if ka != kb:
            adj.setdefault(ka, []).append(kb)
            adj.setdefault(kb, []).append(ka)
    seen, loops = set(), []
    for s in adj:
        if s in seen:
            continue
        loop, cur = [s], s
        seen.add(s)
        while True:
            nxt = [p for p in adj[cur] if p not in seen]
            if not nxt:
                break
            cur = nxt[0]
            seen.add(cur)
            loop.append(cur)
        loops.append(np.array(loop))
    return loops


def circle_fit(p):
    A = np.c_[p[:, 0], p[:, 1], np.ones(len(p))]
    sol = np.linalg.lstsq(A, -(p[:, 0] ** 2 + p[:, 1] ** 2), rcond=None)[0]
    cx, cy = -sol[0] / 2.0, -sol[1] / 2.0
    r = math.sqrt(max(cx * cx + cy * cy - sol[2], 0.0))
    rms = float(np.sqrt(np.mean((np.hypot(p[:, 0] - cx, p[:, 1] - cy) - r) ** 2)))
    return cx, cy, r, rms


def round_hole(loop):
    # a mesh seam can leave a spike in a hole's slice; it is dropped before the fit is trusted
    keep = np.ones(len(loop), bool)
    for _ in range(4):
        cx, cy, r, _ = circle_fit(loop[keep])
        res = np.abs(np.hypot(loop[:, 0] - cx, loop[:, 1] - cy) - r)
        keep = res < max(0.1, 3.0 * float(np.median(res[keep])))
    return circle_fit(loop[keep])


def cyl(r, x, y, z0, z1):
    return Part.makeCylinder(r, z1 - z0, Vector(x, y, z0))


def slot(r, x, y0, y1, z0, z1):
    if y1 <= y0:
        return cyl(r, x, y0, z0, z1)
    s = cyl(r, x, y0, z0, z1).fuse(cyl(r, x, y1, z0, z1))
    return s.fuse(Part.makeBox(2 * r, y1 - y0, z1 - z0, Vector(x - r, y0, z0))).removeSplitter()


def solid(shape, what):
    require(len(shape.Solids) == 1, "%s came out as %d solids" % (what, len(shape.Solids)))
    return shape.Solids[0]


def flat_edges(solid, z, keep=lambda e: True):
    return [e for e in solid.Edges
            if abs(e.BoundBox.ZMin - z) < 1e-6 and abs(e.BoundBox.ZMax - z) < 1e-6 and keep(e)]


def upright_edges(solid, keep):
    return [e for e in solid.Edges
            if e.BoundBox.XLength < 1e-6 and e.BoundBox.YLength < 1e-6 and keep(e)]


def grams(shape):
    shell = min(shape.Volume, shape.Area * SKIN)
    return RHO_PETG * (shell + INFILL * (shape.Volume - shell))


def fk(bodies, q, n):
    out = []
    for b in bodies:
        T = np.broadcast_to(b["T"], (n, 4, 4)) if b["parent"] < 0 else out[b["parent"]] @ b["T"]
        if b["joint"] is not None:
            a = q.get(b["joint"][0], np.zeros(n))
            rz = np.zeros((n, 4, 4))
            rz[:, 0, 0] = rz[:, 1, 1] = np.cos(a)
            rz[:, 0, 1] = -np.sin(a)
            rz[:, 1, 0] = np.sin(a)
            rz[:, 2, 2] = rz[:, 3, 3] = 1.0
            T = T @ rz
        out.append(T)
    return out


def read_chain(base_el):
    bodies = []

    def vec(el, key, default):
        return np.array([float(v) for v in el.get(key, default).split()])

    def walk(el, parent):
        joints = el.findall("joint")
        require(len(joints) <= 1, "body %s has %d joints" % (el.get("name"), len(joints)))
        joint = None
        if joints:
            j = joints[0]
            require(j.get("type", "hinge") == "hinge" and np.allclose(vec(j, "axis", "0 0 1"), [0, 0, 1])
                    and np.allclose(vec(j, "pos", "0 0 0"), 0.0),
                    "joint %s is not a hinge about its body's own z axis" % j.get("name"))
            joint = (j.get("name"), vec(j, "range", "0 0"))
        inert = el.find("inertial")
        require(inert is not None, "body %s has no inertial" % el.get("name"))
        require(not set(el.attrib) & {"euler", "axisangle", "xyaxes", "zaxis"},
                "body %s is posed in a way this script doesn't read" % el.get("name"))
        T = np.eye(4) if parent < 0 else U.frame(vec(el, "pos", "0 0 0") * 1000.0, vec(el, "quat", "1 0 0 0"))
        bodies.append({"name": el.get("name"), "parent": parent, "joint": joint, "T": T,
                       "mass": float(inert.get("mass")), "com": vec(inert, "pos", "0 0 0") * 1000.0,
                       "sites": {s.get("name"): vec(s, "pos", "0 0 0") * 1000.0 for s in el.findall("site")}})
        me = len(bodies) - 1
        for c in el.findall("body"):
            walk(c, me)

    walk(base_el, -1)
    return bodies


def twin_names():
    twin = open(os.path.join(REPO, "sim", "twin.py"), encoding="utf-8").read()
    reach = open(os.path.join(REPO, "sim", "reach.py"), encoding="utf-8").read()
    xml = re.search(r'^MODEL_XML\s*=\s*Path\(__file__\)\.parent\s*/\s*"([^"]+)"', twin, re.M)
    base = re.search(r'^BASE_BODY\s*=\s*"([^"]+)"', twin, re.M)
    grip = re.search(r'^GRIP_SITE\s*=\s*"([^"]+)"', reach, re.M)
    require(xml and base and grip, "sim/twin.py or sim/reach.py no longer names the model, base or grip site")
    return os.path.join(REPO, "sim", xml.group(1)), base.group(1), grip.group(1)


def export_print(shape, name, P):
    printed = moved(shape, P)
    bb = printed.optimalBoundingBox()
    require(len(printed.Solids) == 1 and printed.isValid(), "%s is not one valid solid" % name)
    require(abs(bb.ZMin) <= 1e-3, "%s does not sit on the bed (zmin %.4f)" % (name, bb.ZMin))
    require(max(bb.XLength, bb.YLength, bb.ZLength) <= BED - BED_MARGIN + 1e-6,
            "%s is %.1f x %.1f x %.1f, past the %.0f mm bed less %.0f"
            % (name, bb.XLength, bb.YLength, bb.ZLength, BED, BED_MARGIN))
    step("print %-13s %6.1f x %6.1f x %6.1f mm, %4.0f g" % (name, bb.XLength, bb.YLength, bb.ZLength, grams(printed)))
    printed.exportStep(os.path.join(OUT, name + ".step"))
    Mesh.Mesh(printed.tessellate(TESS)).write(os.path.join(OUT, name + ".stl"))
    fcstd = os.path.join(OUT, name + ".FCStd")
    if os.path.exists(fcstd):
        os.remove(fcstd)  # saveAs over an existing file leaves a .FCBak beside it
    doc = FreeCAD.newDocument(name)
    obj = doc.addObject("Part::Feature", name)
    obj.Shape = printed
    doc.recompute()
    doc.saveAs(fcstd)
    FreeCAD.closeDocument(doc.Name)


def main():
    step("=== build start ===")
    require(os.environ.get("KE50_KIT_DIR"), "KE50_KIT_DIR is not set: point it at the KE 50 kit folder")
    layout = json.loads(U.LAYOUT.read_text(encoding="utf-8"))
    study = json.loads((U.HERE / "u_cell.json").read_text(encoding="utf-8"))
    step("composing the U from the kit")
    u = U.compose(layout)
    k63 = u["k63"]

    # ------------------------------------------------------------ frames
    t = np.asarray(u["travel"], float)
    pick_mm = float(study["stop"]["pick_mm"])
    m1 = U.centre_line(u, -pick_mm)
    floor = float(u["floor"])
    K = U.shift(m1[0], m1[1], floor) @ U.rot_z(math.degrees(math.atan2(t[1], t[0])))
    Ki = np.linalg.inv(K)
    pick = xy_of(Ki, [U.at(u["segs"], pick_mm)[0]])[0]
    lat = U.cross2(t, u["segs"][-1][2] - u["drive_xy"])
    place = pick + np.array([0.0, lat])
    step("L: m1 at kit (%.3f, %.3f), desk z %.3f; pick at L (%.2f, %.2f), place at (%.2f, %.2f)"
         % (m1[0], m1[1], floor, pick[0], pick[1], place[0], place[1]))
    require(abs(np.hypot(*pick) - study["layout"]["m1_to_pick_mm"]) < 0.05,
            "pick is %.2f from m1, the study says %.2f" % (np.hypot(*pick), study["layout"]["m1_to_pick_mm"]))

    xml_path, base_name, grip_name = twin_names()
    root = ET.parse(xml_path).getroot()
    require(root.find("compiler").get("angle") == "radian", "the arm model's angles are not in radians")
    base_el = root.find(".//body[@name='%s']" % base_name)
    bodies = read_chain(base_el)
    first = [b for b in bodies if b["parent"] == 0 and b["joint"]]
    require(len(first) == 1, "the base carries %d jointed bodies, expected j1's alone" % len(first))
    m1_base = first[0]["T"][:3, 3]
    mount = study["mount"]
    require(abs(m1_base[2] - mount["m1_above_base_mm"]) < 0.1,
            "m1 is %.2f above the base in the model, %.2f in the study" % (m1_base[2], mount["m1_above_base_mm"]))
    z_base = float(mount["base_above_desk_mm"])
    require(abs(z_base + m1_base[2] - mount["m1_above_desk_mm"]) < 0.15, "the study's mount heights disagree")
    psi = float(mount["base_heading_deg"])
    R = U.rot_z(psi)
    off = -(R[:2, :2] @ m1_base[:2])
    B = U.shift(off[0], off[1], z_base) @ R
    step("arm base: origin at L (%.2f, %.2f, %.2f), +x heading %.3f deg from the travel"
         % (off[0], off[1], z_base, psi))

    # ------------------------------------------------------------ the arm's base, from its meshes
    meshdir = os.path.join(os.path.dirname(xml_path), root.find("compiler").get("meshdir", ""))
    files = {}
    for m in root.find("asset").findall("mesh"):
        require("scale" not in m.attrib, "mesh %s is scaled; this script reads it at scale 1" % m.get("file"))
        files[m.get("name") or os.path.splitext(m.get("file"))[0]] = os.path.join(meshdir, m.get("file"))
    geoms = {}
    for g in base_el.findall("geom"):
        if not g.get("mesh"):
            continue
        require(not set(g.attrib) & {"euler", "axisangle", "xyaxes", "zaxis"},
                "base geom %s is posed in a way this script doesn't read" % g.get("mesh"))
        pos = np.array([float(v) for v in g.get("pos", "0 0 0").split()])
        rot = U.frame(pos, [float(v) for v in g.get("quat", "1 0 0 0").split()])
        geoms[g.get("mesh")] = (stl_tris(files[g.get("mesh")]) @ rot[:3, :3].T + pos) * 1000.0
    plate_name = min(geoms, key=lambda k: geoms[k][:, :, 2].min())
    plate = geoms[plate_name]
    pv = np.unique(plate.reshape(-1, 3), axis=0)
    z_b = float(pv[:, 2].min())
    rear_x = float(min(g[:, :, 0].min() for g in geoms.values()))
    step("arm base plate %s: underside at base z %.2f, rearmost point of the base x %.2f"
         % (plate_name, z_b, rear_x))

    levels = []
    for dz in HOLE_SLICE:
        fits = [round_hole(lp) for lp in slice_loops(plate, z_b + dz + 1e-4) if len(lp) >= 8]
        levels.append([f for f in fits if HOLE_R[0] <= f[2] <= HOLE_R[1] and f[3] < 0.05])
    holes = []
    for cx, cy, r, _ in levels[0]:
        if any(math.hypot(cx - f[0], cy - f[1]) < 0.2 and abs(r - f[2]) < 0.05 for f in levels[1]):
            near = pv[np.hypot(pv[:, 0] - cx, pv[:, 1] - cy) <= 2.2 * r]
            holes.append((cx, cy, r, float(near[:, 2].max())))
    require(len(holes) == 4, "found %d M4 holes in the arm base, expected 4" % len(holes))
    holes.sort()
    tops = [h[3] for h in holes]
    require(max(tops) - min(tops) < 0.3, "the base's four holes have different seats %s" % tops)
    t_plate = max(tops) - z_b
    for cx, cy, r, top in holes:
        step("arm base hole at base (%.2f, %.2f) r %.2f, countersink top z %.2f" % (cx, cy, r, top))
    screw = next((L for L in DIN7991_L if L - t_plate >= MIN_GRIP_M4), None)
    require(screw is not None, "no stock DIN 7991 length grips %.1f mm under a %.1f mm plate" % (MIN_GRIP_M4, t_plate))
    pilot = screw - t_plate + M4_TAP_PAST
    step("arm screws: DIN 7991 M4x%d through the %.2f mm plate, %.2f mm of thread, pilot %.2f deep"
         % (screw, t_plate, screw - t_plate, pilot))

    # ------------------------------------------------------------ top block outline, tube section
    band = pv[pv[:, 0] <= pv[:, 0].min() + REAR_BAND]
    sweep = [(rear_x + DECK_MARGIN, band[:, 1].min()), (rear_x + DECK_MARGIN, band[:, 1].max())]
    deck_poly = thin(hull2(np.vstack([pv[:, :2], sweep])), 0.2)
    deck_face = grown(deck_poly, DECK_MARGIN)
    deck_bb = deck_face.BoundBox
    step("top block outline: %d corners, x %.2f..%.2f y %.2f..%.2f in the base frame"
         % (len(deck_poly), deck_bb.XMin, deck_bb.XMax, deck_bb.YMin, deck_bb.YMax))
    require(abs(deck_bb.XMin - rear_x) < 0.05, "the top block's back is not flush with the arm's rearmost point")

    deck_top = z_base + z_b
    col_top = BED - BED_MARGIN
    deck_t = deck_top - col_top
    require(deck_t >= max(pilot, DECK_SEAT) + MIN_FLOOR, "the top block is %.1f thick, too thin for its bolts" % deck_t)

    x0 = rear_x + CLAMP_LEDGE
    best = None
    for x1 in np.arange(x0 + COL_MIN, deck_poly[:, 0].max(), 0.5):
        spans = [span_at(deck_poly, x) for x in np.arange(x0, x1 + 1e-9, 0.5)]
        hw = min(min(s[1] for s in spans), -max(s[0] for s in spans)) + DECK_MARGIN - COL_SIDE
        if 2 * hw < COL_MIN:
            continue
        W, H = x1 - x0, 2 * hw
        w, h = W - 2 * WALL, H - 2 * WALL
        imin = min((W * H ** 3 - w * h ** 3) / 12.0, (H * W ** 3 - h * w ** 3) / 12.0)
        if best is None or imin > best[0]:
            best = (imin, float(x1), float(hw))
    require(best is not None, "no tube fits under the arm")
    _, x1, hw = best
    xm = (x0 + x1) / 2.0
    bosses = [(x0 + BOSS_IN, 0.0), (x1 - BOSS_IN, 0.0), (xm, -hw + BOSS_IN), (xm, hw - BOSS_IN)]
    for bx, by in bosses:
        gap = min(math.hypot(bx - h[0], by - h[1]) for h in holes)
        require(gap >= BOLT_GAP, "a top-block bolt is %.1f mm from an arm screw" % gap)
    for x, y in ((x0, -hw), (x1, -hw), (x1, hw), (x0, hw)):
        require(deck_face.isInside(Vector(x, y, 0), 1e-6, True), "the tube's corner (%.1f, %.1f) is outside the top block" % (x, y))

    r = CORNER_R
    outer = grown([(x0 + r, -hw + r), (x1 - r, -hw + r), (x1 - r, hw - r), (x0 + r, hw - r)], r)
    inner = poly_face([(x0 + WALL, -hw + WALL), (x1 - WALL, -hw + WALL), (x1 - WALL, hw - WALL), (x0 + WALL, hw - WALL)])

    # ------------------------------------------------------------ the U: feet, legs and the bar
    insts = [i for i in u["insts"] if i["role"] != "chain"]

    def box_L(inst):
        q = U.corners(list(inst["lo"]) + list(inst["hi"])) @ Ki.T
        return q[:, :3].min(axis=0), q[:, :3].max(axis=0)

    def kind(inst):
        return U.describe(k63.parts[inst["part"]]["name"])["kind"]

    boxes = {id(i): box_L(i) for i in insts}
    feet = [i for i in insts if abs(i["lo"][2] - floor) < 0.05 and not U.FASTENER.search(k63.parts[i["part"]]["name"])]
    front = [i for i in feet if abs((boxes[id(i)][0][0] + boxes[id(i)][1][0]) / 2) <= FOOT_REACH]
    sides = {s: [i for i in front if np.sign(boxes[id(i)][0][1] + boxes[id(i)][1][1]) == s] for s in (-1, 1)}
    require(len(sides[-1]) == 2 and len(sides[1]) == 2,
            "found %d and %d feet near the pick line, expected 2 under each leg" % (len(sides[-1]), len(sides[1])))
    roles = {s: {i["role"] for i in v} for s, v in sides.items()}
    # both ends stand on a KE-0006 leg: the idler's own, and under the drive the copy u_desk places as its stand
    require(roles[-1] == {"idler"} and roles[1] == {"stand"},
            "the feet near the pick line belong to %s, expected the idler's leg's and the drive end's leg's" % roles)
    foot_h = [boxes[id(i)][1][2] for i in front]
    require(max(foot_h) - min(foot_h) < 0.05, "the front feet are not all one height: %s" % foot_h)
    foot_h = float(np.mean(foot_h))
    screws = {}
    for f in front:
        lo, hi = boxes[id(f)]
        hit = [i for i in insts if kind(i) == "screw" and boxes[id(i)][0][2] < hi[2]
               and all(lo[k] <= (boxes[id(i)][0][k] + boxes[id(i)][1][k]) / 2 <= hi[k] for k in (0, 1))]
        require(len(hit) == 1, "a front foot holds %d screws, expected 1" % len(hit))
        s = hit[0]
        size = re.search(r"M(\d+)x(\d+)", U.describe(k63.parts[s["part"]]["name"])["item"])
        require(size, "can't read the foot screw's size")
        slo, shi = boxes[id(s)]
        seat = float(shi[2]) - float(size.group(2))
        require(MIN_FLOOR <= seat <= foot_h - MIN_FLOOR, "the foot screw's head seats at z %.2f" % seat)
        screws[id(f)] = (float((slo[0] + shi[0]) / 2), float((slo[1] + shi[1]) / 2), seat, s,
                         U.describe(k63.parts[s["part"]]["name"])["item"])
    for f in front:
        x, y, seat, _, item = screws[id(f)]
        step("foot %s (%s) at L (%.2f, %.2f): %s, head seated at z %.2f; the bar takes its place"
             % (U.describe(k63.parts[f["part"]]["name"])["item"], f["role"], x, y, item, seat))
    replaced = {id(f) for f in front} | {id(v[3]) for v in screws.values()}

    flo = np.min([boxes[id(f)][0] for f in front], axis=0)
    fhi = np.max([boxes[id(f)][1] for f in front], axis=0)
    xb0, xb1 = float(flo[0] - BAR_SIDE), float(fhi[0] + BAR_SIDE)
    ya, yb = float(flo[1] - BAR_END), float(fhi[1] + BAR_END)
    bar_cx, bar_w = (xb0 + xb1) / 2.0, xb1 - xb0
    step("bar: X %.2f..%.2f (%.1f wide), Y %.2f..%.2f, %.2f thick (the feet's height)"
         % (xb0, xb1, bar_w, ya, yb, foot_h))

    lim_lo, lim_hi = -math.inf, math.inf
    for i in insts:
        if id(i) in replaced:
            continue
        lo, hi = boxes[id(i)]
        if hi[0] <= xb0 or lo[0] >= xb1 or lo[2] >= foot_h + SPLICE_T + SPLICE_ROOM or hi[1] <= ya or lo[1] >= yb:
            continue
        if hi[1] <= 0.0:
            lim_lo = max(lim_lo, float(hi[1]))
        elif lo[1] >= 0.0:
            lim_hi = min(lim_hi, float(lo[1]))
        else:
            require(False, "%s straddles m1 on the bar" % U.describe(k63.parts[i["part"]]["name"])["item"])
    step("bar top is clear of the legs between Y %.2f and %.2f" % (lim_lo, lim_hi))

    # ------------------------------------------------------------ tube and top block solids
    col_local = outer.extrude(Vector(0, 0, col_top - foot_h)).cut(inner.extrude(Vector(0, 0, col_top - foot_h)))
    for bx, by in bosses:
        col_local = col_local.fuse(cyl(BOSS_R, bx, by, 0.0, col_top - foot_h))
    col_local = col_local.removeSplitter()
    sec = [f for f in col_local.Faces if f.BoundBox.ZMax < 1e-6]
    require(len(sec) == 1, "the tube's section is %d faces" % len(sec))
    sec = sec[0]
    I2 = np.array([[sec.MatrixOfInertia.A11, sec.MatrixOfInertia.A12],
                   [sec.MatrixOfInertia.A21, sec.MatrixOfInertia.A22]])
    c_sec = np.array([sec.CenterOfMass.x, sec.CenterOfMass.y])
    engage = DECK_BOLT - DECK_SEAT
    for bx, by in bosses:
        col_local = col_local.cut(cyl(M4_TAP / 2, bx, by, col_top - foot_h - engage - M4_TAP_PAST, col_top - foot_h + 1))
    col_local = solid(col_local, "the tube")
    M_col = U.shift(off[0], off[1], foot_h) @ R
    column = moved(col_local, M_col)
    step("tube: %.1f x %.1f outside (base x %.2f..%.2f), wall %.1f, %.1f tall; section %.0f mm^2, "
         "I %.0f / %.0f mm^4, centroid at base (%.2f, %.2f)"
         % (x1 - x0, 2 * hw, x0, x1, WALL, col_top - foot_h, sec.Area, I2[0, 0], I2[1, 1], c_sec[0], c_sec[1]))

    deck_local = deck_face.extrude(Vector(0, 0, deck_t))
    deck_local = deck_local.makeFillet(EDGE_R, flat_edges(deck_local, deck_t))
    for cx, cy, _, _ in holes:
        deck_local = deck_local.cut(cyl(M4_TAP / 2, cx, cy, deck_t - pilot, deck_t + 1))
    for bx, by in bosses:
        deck_local = deck_local.cut(cyl(M4_HEAD_D / 2, bx, by, DECK_SEAT, deck_t + 1))
        deck_local = deck_local.cut(cyl(M4_CLEAR / 2, bx, by, -1.0, DECK_SEAT + 0.01))
    deck_local = solid(deck_local, "the top block")
    deck = moved(deck_local, U.shift(off[0], off[1], col_top) @ R)
    require(abs(deck.BoundBox.ZMax - deck_top) < 1e-6, "the top block's top is not where the arm sits")
    step("top block: %.2f thick, z %.2f..%.2f; bolts ISO 4762 M4x%d seated %.1f above its underside"
         % (deck_t, col_top, deck_top, DECK_BOLT, DECK_SEAT))

    # ------------------------------------------------------------ the arm's weight: foot and stiffness
    m_col, m_dk = grams(col_local) / 1000.0, grams(deck_local) / 1000.0
    m_fix = m_col + m_dk
    c_fix = (m_col * np.array([col_local.CenterOfMass.x, col_local.CenterOfMass.y])
             + m_dk * np.array([deck_local.CenterOfMass.x, deck_local.CenterOfMass.y])) / m_fix
    masses = np.array([b["mass"] for b in bodies])
    jn = [b["joint"] for b in bodies if b["joint"]]
    require(len(jn) >= 4, "the arm has %d joints" % len(jn))
    axes = [joint_grid(rg[0], rg[1], s) for (_, rg), s in zip(jn[:4], J_STEP_DEG)]
    rest = np.meshgrid(*axes[1:], indexing="ij")
    n = rest[0].size
    gb = [k for k, b in enumerate(bodies) if grip_name in b["sites"]]
    require(len(gb) == 1, "no body carries the grip site %s" % grip_name)
    gb = gb[0]
    site = bodies[gb]["sites"][grip_name]
    p_top = np.array([c_sec[0], c_sec[1], col_top - z_base])
    Lc = col_top - foot_h
    Einv = np.linalg.inv(E_PETG * I2)
    worst, m_max, cog = None, 0.0, []
    for a1 in axes[0]:
        q = {jn[0][0]: np.full(n, a1)}
        for (name, _), g in zip(jn[1:4], rest):
            q[name] = g.ravel()
        Ts = fk(bodies, q, n)
        com = np.stack([Ts[k][:, :3, :3] @ b["com"] + Ts[k][:, :3, 3] for k, b in enumerate(bodies)], 1)
        grip = Ts[gb][:, :3, :3] @ site + Ts[gb][:, :3, 3]
        d = com[:, :, :2] - c_sec
        mom = np.vstack([-G * (masses * d[:, :, 1]).sum(1), G * (masses * d[:, :, 0]).sum(1)])
        kap = Einv @ mom
        phi = kap * Lc
        r_ = grip - p_top
        delta = np.stack([kap[1] * Lc ** 2 / 2 + phi[1] * r_[:, 2],
                          -kap[0] * Lc ** 2 / 2 - phi[0] * r_[:, 2],
                          phi[0] * r_[:, 1] - phi[1] * r_[:, 0]], 1)
        mag = np.linalg.norm(delta, axis=1)
        m_abs = np.hypot(*mom) / 1000.0
        m_max = max(m_max, float(m_abs.max()))
        k = int(np.argmax(mag))
        if worst is None or mag[k] > worst[0]:
            worst = (float(mag[k]), float(m_abs[k]), float(np.hypot(*(grip[k, :2] - m1_base[:2]))),
                     float(grip[k, 2] + z_base))
        sys_xy = ((masses[None, :, None] * com[:, :, :2]).sum(1) + m_fix * c_fix) / (masses.sum() + m_fix)
        cog.append(hull2(xy_of(B, sys_xy)))
    cog = hull2(np.vstack(cog))
    step("arm: %.3f kg over %d poses; tube and top block about %.0f g; most moment on the tube %.3f N m"
         % (masses.sum(), n * len(axes[0]), m_fix * 1000.0, m_max))
    step("stiffness: the tube as a cantilever fixed at the foot, E %.0f MPa, under the arm's own weight: at most "
         "%.3f mm at the grip, with %.3f N m on the tube, the grip %.0f mm out from m1 and %.0f above the desk"
         % (E_PETG, worst[0], worst[1], worst[2], worst[3]))

    col_corners = xy_of(M_col, [(x0, -hw), (x1, -hw), (x1, hw), (x0, hw)])
    foot = grown(hull2(np.vstack([col_corners, cog])), FOOT_MARGIN)
    fb = foot.BoundBox
    step("foot: X %.1f..%.1f Y %.1f..%.1f; centre of mass of arm, tube and top block reaches X %.1f..%.1f, "
         "Y %.1f..%.1f" % (fb.XMin, fb.XMax, fb.YMin, fb.YMax, cog[:, 0].min(), cog[:, 0].max(),
                           cog[:, 1].min(), cog[:, 1].max()))

    # ------------------------------------------------------------ joints
    sh = SPLICE_HOLE + SPLICE_END
    span = BED - BED_MARGIN
    w1 = (lim_lo + SPLICE_GAP + sh, min(fb.YMin - JOINT_CLEAR, ya + span))
    w2 = (max(fb.YMax + JOINT_CLEAR, yb - span), lim_hi - SPLICE_GAP - sh)
    require(w1[0] <= w1[1] and w2[0] <= w2[1], "no room for a joint: windows %s and %s" % (w1, w2))
    y_j1, y_j2 = sum(w1) / 2.0, sum(w2) / 2.0
    require(y_j2 - y_j1 <= span, "the tower's bar is %.1f long" % (y_j2 - y_j1))
    step("joints at Y %.2f (window %.1f..%.1f) and %.2f (window %.1f..%.1f)" % (y_j1, w1[0], w1[1], y_j2, w2[0], w2[1]))

    # ------------------------------------------------------------ tower
    def at_joint(e):
        return any(abs(e.BoundBox.YMin - y) < 1e-6 and abs(e.BoundBox.YMax - y) < 1e-6 for y in (y_j1, y_j2))

    base_face = poly_face([(xb0, y_j1), (xb1, y_j1), (xb1, y_j2), (xb0, y_j2)]).fuse(foot).removeSplitter()
    require(len(base_face.Faces) == 1, "the tower's foot outline is %d faces" % len(base_face.Faces))
    base_face = base_face.Faces[0]
    tower = base_face.extrude(Vector(0, 0, foot_h))
    tower = tower.makeFillet(EDGE_R, flat_edges(tower, foot_h, lambda e: not at_joint(e)))
    tower = tower.fuse(column).removeSplitter()
    tap3 = M3_LEN - (SPLICE_T - M3_HEAD_H) + M3_TAP_PAST
    require(foot_h - tap3 >= MIN_FLOOR, "the joining bolts' holes leave %.1f under them" % (foot_h - tap3))
    hx = (bar_cx - bar_w / 2 + SPLICE_SIDE, bar_cx + bar_w / 2 - SPLICE_SIDE)
    for y in (y_j1 + SPLICE_HOLE, y_j2 - SPLICE_HOLE):
        for x in hx:
            tower = tower.cut(cyl(M3_TAP / 2, x, y, foot_h - tap3, foot_h + 1))
    tower = solid(tower, "the tower")

    # ------------------------------------------------------------ end bars
    def end_bar(y_out, y_in, fixed):
        lo, hi = min(y_out, y_in), max(y_out, y_in)
        bar = Part.makeBox(bar_w, hi - lo, foot_h, Vector(xb0, lo, 0))
        bar = bar.makeFillet(CORNER_R, upright_edges(bar, lambda e: abs(e.BoundBox.YMin - y_out) < 1e-6))
        bar = bar.makeFillet(EDGE_R, flat_edges(bar, 0.0, lambda e: not at_joint(e)))
        for f in front:
            x, y, seat, _, _ = screws[id(f)]
            if not lo < y < hi:
                continue
            s = 0.0 if fixed else SLOT
            bar = bar.cut(slot(M4_HEAD_D / 2, x, y - s, y + s, -1.0, seat))
            bar = bar.cut(slot(M4_CLEAR / 2, x, y - s, y + s, seat - 0.01, foot_h + 1))
        y = y_in + (SPLICE_HOLE if y_in < y_out else -SPLICE_HOLE)
        for x in hx:
            bar = bar.cut(cyl(M3_TAP / 2, x, y, foot_h - tap3, foot_h + 1))
            bar = bar.cut(Part.makeCone(M3_TAP / 2, LEAD_IN_D / 2, LEAD_IN_H, Vector(x, y, foot_h - LEAD_IN_H)))
            bar = bar.cut(cyl(LEAD_IN_D / 2, x, y, foot_h, foot_h + 1))
        return solid(bar, "a bar")

    idler_bar = end_bar(ya, y_j1, False)
    drive_bar = end_bar(yb, y_j2, True)
    require(y_j1 - ya > yb - y_j2, "the idler side's bar is the shorter one; long_bar and short_bar are misnamed")

    # ------------------------------------------------------------ joining plate
    joiner = Part.makeBox(bar_w, 2 * sh, SPLICE_T, Vector(xb0, y_j1 - sh, foot_h))
    joiner = joiner.makeFillet(CORNER_R, upright_edges(joiner, lambda e: True))
    joiner = joiner.makeFillet(EDGE_R, flat_edges(joiner, foot_h + SPLICE_T))
    for y in (y_j1 - SPLICE_HOLE, y_j1 + SPLICE_HOLE):
        for x in hx:
            joiner = joiner.cut(cyl(M3_HEAD_D / 2, x, y, foot_h + SPLICE_T - M3_HEAD_H, foot_h + SPLICE_T + 1))
            joiner = joiner.cut(cyl(M3_CLEAR / 2, x, y, foot_h - 1, foot_h + SPLICE_T + 1))
    joiner = solid(joiner, "a joining plate")
    joiner2 = moved(joiner, U.shift(0.0, y_j2 - y_j1, 0.0))

    # ------------------------------------------------------------ checks
    pieces = [("tower", tower), ("top_block", deck), ("long_bar", idler_bar), ("short_bar", drive_bar),
              ("joining_plate", joiner), ("joining_plate 2", joiner2)]
    for a in range(len(pieces)):
        for b in range(a + 1, len(pieces)):
            v = pieces[a][1].common(pieces[b][1]).Volume
            require(v < 1e-3, "%s and %s overlap by %.3f mm^3" % (pieces[a][0], pieces[b][0], v))

    lo_all = np.array([i["lo"] for i in u["insts"]])
    hi_all = np.array([i["hi"] for i in u["insts"]])
    tested, seen = 0, set()
    for name, shape in pieces:
        kit_shape = moved(shape, K)
        bb = kit_shape.BoundBox
        near = np.nonzero((lo_all[:, 0] < bb.XMax + NEAR) & (hi_all[:, 0] > bb.XMin - NEAR)
                          & (lo_all[:, 1] < bb.YMax + NEAR) & (hi_all[:, 1] > bb.YMin - NEAR)
                          & (lo_all[:, 2] < bb.ZMax + NEAR) & (hi_all[:, 2] > bb.ZMin - NEAR))[0]
        for k in near:
            inst = u["insts"][k]
            if id(inst) in replaced:
                seen.add(id(inst))
                continue
            tested += 1
            lo, hi = inst["lo"], inst["hi"]
            box = Part.makeBox(*np.maximum(hi - lo, 1e-3), Vector(*lo))
            v = kit_shape.common(box).Volume
            require(v < 1e-3, "%s runs into %s's bounding box by %.2f mm^3"
                    % (name, U.describe(k63.parts[inst["part"]]["name"])["item"], v))
    require(seen == replaced, "the bars, taken into the kit's frame, miss %d of the feet and screws they replace"
            % len(replaced - seen))
    step("U clearance: no piece enters the bounding box of any U part (%d tested within %.0f mm), "
         "the four front feet and their screws aside, which the bars do sit on" % (tested, NEAR))

    r_lo = (study["layout"]["m1_to_pick_mm"] - study["inputs"]["stated"]["offsets"]["across_mm"]
            - study["inputs"]["stated"]["block_mm"] / math.sqrt(2))
    tips = study["heights"]["grip_site_mm"] - study["heights"]["tip_depth_mm"]
    above = deck.fuse(column)
    pts = np.array([(p.x, p.y, p.z) for p in above.tessellate(0.2)[0]])
    reach_up = float(np.hypot(pts[:, 0], pts[:, 1]).max())
    low_top = max(s.BoundBox.ZMax for _, s in pieces[2:])
    tower_low = [p for p in tower.tessellate(0.2)[0] if p.z <= foot_h + 1e-6]
    reach_low = float(max(math.hypot(p.x, p.y) for p in tower_low))
    step("clearance to the arm and block: the tube and top block stay within %.1f mm of m1 in plan, the "
         "block and jaws come no nearer than %.1f (%.1f clear); the bars, plates and foot stay below z %.1f, "
         "%.1f under the jaw tips at %.1f (the foot reaches %.1f from m1)"
         % (reach_up, r_lo, r_lo - reach_up, max(low_top, foot_h), tips - max(low_top, foot_h), tips, reach_low))
    require(reach_up < r_lo and max(low_top, foot_h) < tips, "a piece reaches the block's or the jaws' path")

    m_t, m_d = grams(tower) / 1000.0, grams(deck) / 1000.0
    c_tower = np.array([tower.CenterOfMass.x, tower.CenterOfMass.y])
    c_deck = np.array([deck.CenterOfMass.x, deck.CenterOfMass.y])
    c_fix_L = xy_of(B, [c_fix])[0]
    edge = math.inf
    for x, y in cog:
        # the foot was sized leaving its own weight out; with it, the centre of mass moves inward
        p = (np.array([x, y]) * (masses.sum() + m_fix) - m_fix * c_fix_L + m_t * c_tower + m_d * c_deck) / (masses.sum() + m_t + m_d)
        v = Vector(float(p[0]), float(p[1]), 0)
        require(base_face.isInside(v, 1e-6, True), "the centre of mass leaves the foot at (%.1f, %.1f)" % tuple(p))
        edge = min(edge, base_face.OuterWire.distToShape(Part.Vertex(v))[0])
    step("foot: with the whole tower, the centre of mass stays %.1f mm inside its edge in every pose" % edge)

    # ------------------------------------------------------------ export
    flip = np.diag([-1.0, 1.0, -1.0, 1.0])
    poses = {}
    for name, shape, rot in (("tower", tower, np.eye(4)), ("top_block", deck, np.eye(4)),
                             ("long_bar", idler_bar, flip), ("short_bar", drive_bar, flip),
                             ("joining_plate", joiner, np.eye(4))):
        bb = moved(shape, rot).optimalBoundingBox()
        P = U.shift(-bb.XMin, -bb.YMin, -bb.ZMin) @ rot
        export_print(shape, name, P)
        poses[name] = P
    second = U.shift(0.0, y_j2 - y_j1, 0.0)
    out = {
        "_what": "Where each printed piece of the arm mount sits, written by cad/ke50/build_mount.py. "
                 "Regenerated on every run; never edit it by hand. Written last: each piece's mesh_sha256 is "
                 "that of its STL as written, and the sim refuses a piece whose file does not match.",
        "frame": "KE-0063's kit frame in mm: the one cad/ke50/u_desk.py's compose() places the U in and "
                 "u_cell.py measures m1, the pick and the place in. Each matrix takes a piece's STL (mm, print "
                 "pose) into it. The sim places a piece with desk_transform(study, u) @ matrix, position "
                 "/ 1000 and mesh scale 0.001, as u_desk.bench_scene places the kit's own parts.",
        "desk_z": round(floor, 4),
        "arm_base": [[round(float(v), 6) for v in row] for row in K @ B],
        "_arm_base": "The SO-101 base body's pose on the top block, base frame to kit frame, mm.",
        "pieces": {},
    }
    for name, mats in (("tower", [np.eye(4)]), ("top_block", [np.eye(4)]), ("long_bar", [np.eye(4)]),
                       ("short_bar", [np.eye(4)]), ("joining_plate", [np.eye(4), second])):
        with open(os.path.join(OUT, name + ".stl"), "rb") as fh:
            mesh_sha256 = hashlib.sha256(fh.read()).hexdigest()
        out["pieces"][name] = {
            "files": [name + ext for ext in (".stl", ".step", ".FCStd")],
            "mesh_sha256": mesh_sha256,
            "count": len(mats),
            "kit_from_stl": [[[round(float(v), 6) for v in row] for row in K @ m @ np.linalg.inv(poses[name])]
                             for m in mats]}
    with open(os.path.join(OUT, "placement.json"), "w", encoding="utf-8") as fh:
        fh.write(json.dumps(out, indent=1) + "\n")
    step("wrote placement.json")
    step("=== build complete ===")


try:
    main()
except Exception:
    step(traceback.format_exc())
    raise
finally:
    _log.close()
