import os
import re
import json
import math
import time
import traceback
from collections import defaultdict

import FreeCAD as App
import Part
import Import
import MeshPart

KIT = os.environ["KE50_KIT_DIR"]
OUT = os.path.join(KIT, "derived")
MESHES = os.path.join(OUT, "meshes")
MODELS = [
    ("KE-0001", "base-kit-cad/KE-0001 v30.step"),
    ("KE-0063", "base-kit-cad/KE-0063 v45.step"),
    ("KE-0012", "bend90-cad/KE-0012 v19.step"),
]
LINEAR_DEFLECTION = 0.5
ANGULAR_DEFLECTION_DEG = 30.0
GEOMETRY_REPS = {
    "ADVANCED_BREP_SHAPE_REPRESENTATION",
    "MANIFOLD_SURFACE_SHAPE_REPRESENTATION",
    "FACETED_BREP_SHAPE_REPRESENTATION",
}
KEEP = {
    "PRODUCT",
    "PRODUCT_DEFINITION",
    "PRODUCT_DEFINITION_FORMATION",
    "PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE",
    "NEXT_ASSEMBLY_USAGE_OCCURRENCE",
    "PRODUCT_DEFINITION_SHAPE",
    "SHAPE_DEFINITION_REPRESENTATION",
    "SHAPE_REPRESENTATION_RELATIONSHIP",
}
TOKEN = re.compile(r"'(?:[^']|'')*'|/\*.*?\*/|;", re.S)
HEAD = re.compile(r"\s*#(\d+)\s*=\s*([A-Z0-9_]+)\s*\(", re.S)
REF = re.compile(r"#(\d+)")
BARE = re.compile(r"[^,()]+")

os.makedirs(MESHES, exist_ok=True)
_log = open(os.path.join(OUT, "convert.log"), "w", encoding="utf-8")


def step(msg):
    _log.write(msg + "\n")
    _log.flush()


def require(cond, msg):
    if not cond:
        step("FAIL: " + msg)
        raise RuntimeError(msg)


def decode(s):
    s = re.sub(r"[\r\n]", "", s)
    s = re.sub(r"\\X2\\((?:[0-9A-Fa-f]{4})+)\\X0\\",
               lambda m: "".join(chr(int(m.group(1)[k:k + 4], 16)) for k in range(0, len(m.group(1)), 4)), s)
    s = re.sub(r"\\X\\([0-9A-Fa-f]{2})", lambda m: chr(int(m.group(1), 16)), s)
    s = re.sub(r"\\S\\(.)", lambda m: chr(ord(m.group(1)) + 128), s)
    return s.replace("\\\\", "\\")


def parse_args(s, i):
    vals = []
    while True:
        while s[i] in " \r\n\t,":
            i += 1
        c = s[i]
        if c == ")":
            return vals, i + 1
        if c == "(":
            sub, i = parse_args(s, i + 1)
            vals.append(sub)
        elif c == "'":
            j = i + 1
            buf = []
            while True:
                k = s.index("'", j)
                buf.append(s[j:k])
                if s[k + 1:k + 2] == "'":
                    buf.append("'")
                    j = k + 2
                else:
                    i = k + 1
                    break
            vals.append(("str", decode("".join(buf))))
        elif c == "#":
            m = REF.match(s, i)
            vals.append(("ref", int(m.group(1))))
            i = m.end()
        else:
            m = BARE.match(s, i)
            tok = m.group(0).strip()
            i = m.end()
            if s[i:i + 1] == "(":
                sub, i = parse_args(s, i + 1)
                vals.append(("typed", tok, sub))
            else:
                vals.append(("tok", tok))


def step_tree(path):
    text = open(path, encoding="latin-1").read()
    data = text[text.index("DATA;") + 5:]
    byt = defaultdict(list)
    brep = set()
    start = 0
    for m in TOKEN.finditer(data):
        if m.group(0) != ";":
            continue
        e = data[start:m.start()]
        start = m.end()
        h = HEAD.match(e)
        if not h:
            continue
        typ = h.group(2)
        if typ in GEOMETRY_REPS:
            brep.add(int(h.group(1)))
        if typ in KEEP:
            byt[typ].append((int(h.group(1)), parse_args(e, h.end())[0]))
    product = {eid: a[1][1] for eid, a in byt["PRODUCT"]}
    formation = {}
    for t in ("PRODUCT_DEFINITION_FORMATION", "PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE"):
        for eid, a in byt[t]:
            formation[eid] = a[2][1]
    pd_name = {eid: product[formation[a[2][1]]] for eid, a in byt["PRODUCT_DEFINITION"]}
    children = defaultdict(list)
    child_pds = set()
    for eid, a in byt["NEXT_ASSEMBLY_USAGE_OCCURRENCE"]:
        children[a[3][1]].append(a[4][1])
        child_pds.add(a[4][1])
    shape_of = {eid: a[2][1] for eid, a in byt["PRODUCT_DEFINITION_SHAPE"] if a[2][0] == "ref"}
    reps = defaultdict(set)
    for eid, a in byt["SHAPE_DEFINITION_REPRESENTATION"]:
        if a[0][1] in shape_of:
            reps[shape_of[a[0][1]]].add(a[1][1])
    linked = set(brep)
    for eid, a in byt["SHAPE_REPRESENTATION_RELATIONSHIP"]:
        r1, r2 = a[2][1], a[3][1]
        if r2 in brep:
            linked.add(r1)
        if r1 in brep:
            linked.add(r2)
    has_geometry = {pd for pd, srs in reps.items() if srs & linked}
    roots = [pd for pd in pd_name if pd not in child_pds]
    require(len(roots) == 1, "%s: expected one root product, found %d" % (path, len(roots)))
    expected = defaultdict(int)

    def walk(pd):
        if not children[pd] or pd in has_geometry:
            expected[pd_name[pd]] += 1
        for c in children[pd]:
            walk(c)

    walk(roots[0])
    return {
        "root": pd_name[roots[0]],
        "expected": dict(expected),
        "leaves": {pd_name[pd] for pd in pd_name if not children[pd]},
        "assemblies": {pd_name[pd] for pd in pd_name if children[pd]},
        "own": {pd_name[pd] for pd in has_geometry if children[pd]},
        "bare_leaves": sorted({pd_name[pd] for pd in pd_name if not children[pd] and pd not in has_geometry}),
    }


def strip_digits(s):
    return s.rstrip("0123456789")


def resolve(label, names):
    if label in names:
        return label
    hits = sorted(n for n in names if strip_digits(n) == strip_digits(label))
    require(len(hits) == 1, "label %r resolves to %r" % (label, hits))
    return hits[0]


def box(bb):
    return [round(v, 4) for v in (bb.XMin, bb.YMin, bb.ZMin, bb.XMax, bb.YMax, bb.ZMax)]


def union(boxes):
    return [min(b[k] for b in boxes) for k in range(3)] + [max(b[k] for b in boxes) for k in range(3, 6)]


def local_copy(shape):
    c = shape.copy()
    c.Placement = App.Placement()
    return c


def signature(shape):
    return shape.Volume, box(shape.optimalBoundingBox(False, False))


def same(a, b):
    return (abs(a[0] - b[0]) <= 1e-6 * max(1.0, abs(a[0]))
            and all(abs(x - y) <= 1e-3 for x, y in zip(a[1], b[1])))


meshes = {}
by_name = defaultdict(list)
used_files = set()
failed = []


def mesh_for(name, shape):
    sig = signature(shape)
    for key in by_name[name]:
        if same(meshes[key]["sig"], sig):
            return key
    key = name if not by_name[name] else "%s~%d" % (name, len(by_name[name]) + 1)
    base = re.sub(r"[^A-Za-z0-9._-]+", "_", key).strip("_") or "part"
    fname = base + ".stl"
    n = 2
    while fname.lower() in used_files:
        fname = "%s_%d.stl" % (base, n)
        n += 1
    m = MeshPart.meshFromShape(Shape=shape, LinearDeflection=LINEAR_DEFLECTION,
                               AngularDeflection=math.radians(ANGULAR_DEFLECTION_DEG), Relative=False)
    entry = {"name": name, "file": None, "mesh": m, "triangles": m.CountFacets, "sig": sig, "bbox": None}
    if m.CountFacets:
        used_files.add(fname.lower())
        dest = os.path.join(MESHES, fname)
        m.write(dest)
        require(os.path.getsize(dest) == 84 + 50 * m.CountFacets, "%s is not a binary STL" % fname)
        entry["file"] = "meshes/" + fname
        entry["bbox"] = box(m.BoundBox)
    else:
        failed.append(key)
        step("  NO TRIANGLES: %r (volume %.3f)" % (key, sig[0]))
    meshes[key] = entry
    by_name[name].append(key)
    return key


def spot_check(instances):
    chain = [i for i in instances if any(s.startswith("KE-0011") for s in i["path"])]
    legs = [i for i in instances if any(s.startswith("KE-0006") for s in i["path"])]
    require(chain and legs, "spot check: no chain (KE-0011) or legs (KE-0006) found")
    first = next(tuple(i["path"][:k + 1]) for i in legs for k, s in enumerate(i["path"]) if s.startswith("KE-0006"))
    one_leg = union([i["bbox"] for i in legs if tuple(i["path"][:len(first)]) == first])
    ext = [one_leg[3 + a] - one_leg[a] for a in range(3)]
    axis = ext.index(max(ext))
    c = union([i["bbox"] for i in chain])
    g = union([i["bbox"] for i in legs])
    if c[axis] + c[axis + 3] > g[axis] + g[axis + 3]:
        up, height = "+", c[axis + 3] - g[axis]
        low = min(instances, key=lambda i: i["bbox"][axis])
        low_value = low["bbox"][axis]
    else:
        up, height = "-", g[axis + 3] - c[axis]
        low = max(instances, key=lambda i: i["bbox"][axis + 3])
        low_value = low["bbox"][axis + 3]
    step("  spot check: up axis %s%s (one leg spans %s mm)" % (up, "XYZ"[axis], [round(v, 2) for v in ext]))
    step("  spot check: chain top %.3f, legs' floor %.3f, chain top above legs' floor = %.3f mm" % (
        c[axis + 3] if up == "+" else c[axis], g[axis] if up == "+" else g[axis + 3], height))
    step("  spot check: lowest point of the whole model %.3f (%s, path %s)" % (low_value, low["part"], low["path"]))


def convert(tag, rel):
    src = os.path.join(KIT, *rel.split("/"))
    t0 = time.time()
    tree = step_tree(src)
    step("%s: step tree read in %.1f s: root %r, %d leaf products, %d assembly products (%d with own bodies), %d expected instances" % (
        tag, time.time() - t0, tree["root"], len(tree["leaves"]), len(tree["assemblies"]), len(tree["own"]),
        sum(tree["expected"].values())))
    if tree["bare_leaves"]:
        step("  leaf products without geometry in the step file: %r" % tree["bare_leaves"])
    t0 = time.time()
    doc = App.newDocument("ke50_" + tag.replace("-", "_"))
    Import.insert(src, doc.Name, importHidden=True, merge=False, useLinkGroup=False, mode=0)
    step("%s: imported in %.1f s, %d objects" % (tag, time.time() - t0, len(doc.Objects)))
    feats = [o for o in doc.Objects if o.TypeId == "Part::Feature"]
    shapes = {f.Name: f.Shape for f in feats}
    groups = []
    gid = {}
    for f in feats:
        s = shapes[f.Name]
        for k, grp in enumerate(groups):
            if grp[0].isPartner(s):
                grp[1].add(f.Label)
                gid[f.Name] = k
                break
        else:
            gid[f.Name] = len(groups)
            groups.append((s, {f.Label}))
    group_leaf = [sorted(grp[1] & tree["leaves"]) for grp in groups]
    names = tree["leaves"] | tree["assemblies"]
    roots = [o for o in doc.Objects if o.TypeId == "App::Part" and not any(p.TypeId == "App::Part" for p in o.InList)]
    require(len(roots) == 1, "%s: expected one root App::Part, found %d" % (tag, len(roots)))
    step("  root placement %s" % roots[0].Placement)
    instances = []
    cache = {}

    def emit(name, path, make_shape, cache_key, placement):
        if cache_key not in cache:
            cache[cache_key] = mesh_for(name, make_shape())
        key = cache[cache_key]
        q = placement.Rotation.Q
        inst = {
            "part": key,
            "path": path,
            "pos": [round(v, 6) for v in (placement.Base.x, placement.Base.y, placement.Base.z)],
            "quat": [round(v, 9) for v in (q[3], q[0], q[1], q[2])],
            "bbox": None,
        }
        if meshes[key]["file"]:
            m = meshes[key]["mesh"].copy()
            m.transform(placement.toMatrix())
            inst["bbox"] = box(m.BoundBox)
        instances.append(inst)

    def walk(part, path):
        pname = resolve(part.Label, names)
        kids = [k for k in part.Group if k.TypeId != "App::Origin"]
        other = sorted({k.TypeId for k in kids} - {"App::Part", "Part::Feature"})
        require(not other, "%s: unexpected objects %r under %r" % (tag, other, part.Label))
        gp = part.getGlobalPlacement()
        if pname in tree["leaves"]:
            bodies = [k for k in kids if k.TypeId == "Part::Feature"]
            require(bodies and len(bodies) == len(kids), "%s: leaf %r is not a set of bodies" % (tag, pname))
            emit(pname, path, lambda: Part.makeCompound([shapes[b.Name] for b in bodies]),
                 ("bodies",) + tuple(sorted(gid[b.Name] for b in bodies)), gp)
            return
        own = []
        occ = []
        for k in kids:
            if k.TypeId == "App::Part":
                occ.append((resolve(k.Label, names), k))
                continue
            hits = group_leaf[gid[k.Name]]
            require(len(hits) <= 1, "%s: body %r matches several products %r" % (tag, k.Label, hits))
            if hits:
                occ.append((hits[0], k))
            else:
                own.append(k)
        if own:
            require(pname in tree["own"], "%s: %r has bodies %r but no own geometry in the step file" % (
                tag, pname, [k.Label for k in own]))
            emit(pname, path, lambda: Part.makeCompound([shapes[b.Name] for b in own]),
                 ("bodies",) + tuple(sorted(gid[b.Name] for b in own)), gp)
        totals = defaultdict(int)
        for n, _ in occ:
            totals[n] += 1
        seen = defaultdict(int)
        for n, k in occ:
            seen[n] += 1
            seg = n if totals[n] == 1 else "%s#%d" % (n, seen[n])
            if k.TypeId == "App::Part":
                walk(k, path + [seg])
            else:
                emit(n, path + [seg], lambda k=k: local_copy(shapes[k.Name]), ("leaf", gid[k.Name]),
                     k.getGlobalPlacement())

    t0 = time.time()
    walk(roots[0], [resolve(roots[0].Label, names)])
    step("%s: walked and meshed in %.1f s" % (tag, time.time() - t0))
    got = defaultdict(int)
    for inst in instances:
        got[meshes[inst["part"]]["name"]] += 1
    diff = sorted(n for n in set(got) | set(tree["expected"]) if got.get(n, 0) != tree["expected"].get(n, 0))
    for n in diff:
        step("  count mismatch %r: step tree %d, converted %d" % (n, tree["expected"].get(n, 0), got.get(n, 0)))
    require(not diff, "%s: instance counts differ from the step assembly tree" % tag)
    keys = sorted({i["part"] for i in instances})
    count = defaultdict(int)
    for inst in instances:
        count[inst["part"]] += 1
    total = sum(meshes[i["part"]]["triangles"] for i in instances)
    step("%s: count check passed: %d placed instances of %d products (%d unique meshes) match the step tree" % (
        tag, len(instances), len(got), len(keys)))
    step("%s: %d triangles placed in total, %d in its unique meshes" % (
        tag, total, sum(meshes[k]["triangles"] for k in keys)))
    if tag == "KE-0001":
        spot_check(instances)
    manifest = {
        "model": tree["root"],
        "source": rel,
        "units": "mm",
        "tessellation": {
            "linear_deflection_mm": LINEAR_DEFLECTION,
            "angular_deflection_deg": ANGULAR_DEFLECTION_DEG,
            "relative": False,
        },
        "transform": "world = pos + quat (w, x, y, z) applied to the mesh's own frame",
        "triangles_placed": total,
        "parts": {k: {
            "name": meshes[k]["name"],
            "mesh": meshes[k]["file"],
            "triangles": meshes[k]["triangles"],
            "count": count[k],
            "bbox_local": meshes[k]["bbox"],
        } for k in keys},
        "instances": instances,
    }
    with open(os.path.join(OUT, "manifest-%s.json" % tag), "w", encoding="utf-8") as fh:
        json.dump(manifest, fh, indent=1, ensure_ascii=False)
    App.closeDocument(doc.Name)


def main():
    for f in os.listdir(MESHES):
        if f.lower().endswith(".stl"):
            os.remove(os.path.join(MESHES, f))
    for f in os.listdir(OUT):
        if f.startswith("manifest-") and f.endswith(".json"):
            os.remove(os.path.join(OUT, f))
    step("tessellation: linear deflection %.3f mm, angular deflection %.1f deg, absolute" % (
        LINEAR_DEFLECTION, ANGULAR_DEFLECTION_DEG))
    for tag, rel in MODELS:
        convert(tag, rel)
    step("meshes written: %d; without triangles: %r" % (sum(1 for m in meshes.values() if m["file"]), failed))
    step("=== convert complete ===")


try:
    main()
except Exception:
    step(traceback.format_exc())
    raise
finally:
    _log.close()
