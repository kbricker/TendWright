import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from cad.ke50 import u_desk as U  # noqa: E402
from sim.ucell import arm as A  # noqa: E402
from sim.ucell import scene as S  # noqa: E402

# the selftest's limits for plan 1480's vision checks
SHARE = 0.2  # well under: the wrist's worst pose error is at most this share of the jaw margin
OUT = 1.5  # the place check's miss: the block set down this many times place_mm along the chain from the place point
RIDES = 10  # rides stopped by vision, each from its own start and with its own delays
LEAD_S = 1.0  # each ride starts this long at the line's speed short of the trigger, past the line's ramp up to it
SEED = 1480  # the rides' delays are drawn from this seed, so a run repeats
FAR_M = 1000.0  # to see what the arm hides, it is drawn again this far behind the camera, out of the view


def rates(c) -> dict:
    # tag reads a second, the rate each camera renders at in sim time: the line's camera at the detection rate the
    # study sized the stop zone by, the others at their own (u_layout.json)
    line = c["s"]["inputs"]["stated"]["line"]
    return {n: float(line["detect_fps"] if n == line["camera"] else cam["cfg"]["detect_fps"])
            for n, cam in c["cameras"].items()}


def lens(c, name) -> np.ndarray:
    # the camera's intrinsics from its vertical field of view and its resolution: square pixels, the view axis through
    # the image's centre, which OpenCV, counting pixel centres from 0, puts half a pixel short of half the size
    model, res = c["model"], c["cameras"][name]["res"]
    w, h = res["width"], res["height"]
    f = h / 2 / math.tan(math.radians(float(model.cam_fovy[model.camera(f"cell_{name}").id])) / 2)
    return np.array([[f, 0.0, (w - 1) / 2], [0.0, f, (h - 1) / 2], [0.0, 0.0, 1.0]])


def detect(det, rgb) -> list:
    # every tag36h11 in a frame, read by OpenCV's aruco reader: its ID and its black square's four corners in pixels.
    # cell1's libapriltag reader gives the same, and nothing past here knows which read them
    import cv2

    corners, ids, _ = det.detectMarkers(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
    return [] if ids is None else [(int(i), k.reshape(4, 2).astype(float)) for i, k in zip(ids.ravel(), corners)]


def centre(p) -> np.ndarray:
    # a square's centre in the image from its four corners in order round it: where its diagonals cross, which
    # perspective keeps
    a = np.cross(np.r_[p[0], 1.0], np.r_[p[2], 1.0])
    b = np.cross(np.r_[p[1], 1.0], np.r_[p[3], 1.0])
    x = np.cross(a, b)
    return x[:2] / x[2]


def pose(c, name, corners, eye) -> np.ndarray | None:
    # The block from the tag's corners and the camera's model: the tag's pose by OpenCV's square-planar PnP on its
    # black square, carried into the cell by the camera's pose eye (a frame in the cell in mm, OpenCV's axes), and the
    # block's centre half the block and the sticker below the tag's face, along its normal. The corners are turned to
    # run clockwise in the image, whichever reader found them; where they start turns the yaw by quarter turns only,
    # which a cube's grasp and place do not tell apart.
    import cv2

    bc = c["cfg"]["block"]
    h = bc["tag_mm"] / 2
    p = np.asarray(corners, float).reshape(4, 2)
    if float(p[:, 0] @ np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) @ p[:, 1]) < 0:
        p = p[::-1].copy()
    obj = np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])
    ok, rv, tv = cv2.solvePnP(obj, p, lens(c, name), None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    tag = np.eye(4)
    tag[:3, :3], tag[:3, 3] = cv2.Rodrigues(rv)[0], tv.ravel()
    return eye @ tag @ U.shift(0.0, 0.0, -(c["cfg"]["block_mm"] / 2 + bc["sticker_mm"]))


def upright(b) -> np.ndarray:
    # a grasp target from a block's pose: upright at its centre, turned to its yaw
    return U.shift(*b[:3, 3]) @ U.rot_z(S.heading(b[:3, 0]))


class Eyes:
    # The cell's cameras for one run: built when it starts, closed when it ends. Each renders the scene at its own rate
    # in sim time, its next frame due at the next multiple of its period. A frame also carries how much of the tag the
    # arm hides, which each decision reports and none decides on: the view rendered again with the arm taken out shows
    # where the tag would be, so no pose is read for it. Those two passes are skipped without occlusion, and the frame
    # then reports none. A camera's pose comes from the model alone, on state of its own: a fixed camera's from the
    # scene, the wrist camera's by forward kinematics at the arm's measured joints, as on hardware.
    def __init__(self, c, occlusion=True):
        import cv2
        from sim.twin import WRIST_BODY

        mujoco, model = c["mj"], c["model"]
        self.c, self.fps, self.occlusion = c, rates(c), occlusion
        self.next = dict.fromkeys(self.fps, 0.0)
        self.opt = mujoco.MjvOption()
        mujoco.mjv_defaultOption(self.opt)
        S.groups(self.opt)
        self.rs, self.render_s, self.read_s = {}, [], []
        self.arm = np.array([g for g in range(model.ngeom) if model.body(model.geom_bodyid[g]).name.startswith("arm_")])
        self.tag = model.geom("block_tag").id
        # the reader's corners refined to subpixel on the tag's edges, as libapriltag refines its edges: left on whole
        # pixels, a square tag seen near face on reads as its mirror pose and puts the block 12 mm and 56 deg off
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), p)
        self.kin = mujoco.MjData(model)
        self.js = A.joints(c)
        p = c["plans"][0][2]
        self.twin, self.wrist = p["twin"], model.body("arm_" + WRIST_BODY).id
        # the block as the jaws hold it, in the wrist body's frame: the study's grasp, its fixed jaw on the face of the
        # block at rest on the pick, square to the chain, and its moving jaw closed on it
        self.held = np.linalg.inv(self.body(p["study"])) @ A.poses(c)[0][1]
        u, b = c["u"], c["cfg"]["block_mm"]
        self.place = (c["w"] @ np.r_[S.place_point(u, c["s"]), u["chain_top"] + b / 2, 1.0])[:3]

    def close(self) -> None:
        for r in self.rs.values():
            r.close()
        self.rs = {}

    def at(self, ticks) -> None:
        # the scene's kinematics with the arm at these joint ticks and everything else at the model's rest
        mujoco, model, kin = self.c["mj"], self.c["model"], self.kin
        mujoco.mj_resetData(model, kin)
        for i, (a, _) in (self.js.items() if ticks else ()):
            kin.qpos[a] = self.twin.qpos_of(i, ticks[i])[0]
        mujoco.mj_kinematics(model, kin)
        mujoco.mj_camlight(model, kin)

    def body(self, ticks) -> np.ndarray:
        # the wrist body's frame in the cell, mm, at these joint ticks
        self.at(ticks)
        return S.frame_of(self.kin, self.wrist)

    def eye(self, name, ticks=None) -> np.ndarray:
        # the camera's pose, a frame in the cell in mm with OpenCV's axes: MuJoCo's camera looks along its -z with +y
        # up, OpenCV's along +z with +y down
        rides = self.c["cameras"][name]["rides"]
        if rides and ticks is None:
            raise ValueError(f"the {name} camera rides the arm: its pose needs the arm's measured joints")
        self.at(ticks if rides else None)
        k = self.c["model"].camera(f"cell_{name}").id
        t = np.eye(4)
        t[:3, :3] = self.kin.cam_xmat[k].reshape(3, 3) @ np.diag([1.0, -1.0, -1.0])
        t[:3, 3] = self.kin.cam_xpos[k] * 1000.0
        return t

    def project(self, name, p, ticks=None) -> np.ndarray:
        # where a point in the cell, mm, lands in the camera's image, in pixels, by the camera's model alone
        q = lens(self.c, name) @ (np.linalg.inv(self.eye(name, ticks)) @ np.r_[p, 1.0])[:3]
        return q[:2] / q[2]

    def due(self, name) -> bool:
        return self.c["data"].time >= self.next[name] - 1e-9

    def shoot(self, name, phase=None) -> dict:
        # a frame from the camera at the scene's sim time, the chain's links drawn at the line's phase when given
        mujoco, model, data = self.c["mj"], self.c["model"], self.c["data"]
        t0 = time.perf_counter()
        if phase is not None:
            S.draw(self.c, phase)
        mujoco.mj_kinematics(model, data)
        mujoco.mj_camlight(model, data)
        r = self.renderer(name)
        r.update_scene(data, camera=f"cell_{name}", scene_option=self.opt)
        rgb = r.render()
        shown, hid = self.hide(data, name) if self.occlusion else (0, 0)
        t, fps = float(data.time), self.fps[name]
        self.next[name] = (math.floor(t * fps + 1e-6) + 1) / fps
        self.render_s.append(time.perf_counter() - t0)
        return {"cam": name, "t": t, "rgb": rgb, "tag_px": shown, "hidden_px": hid,
                "state": (data.qpos.copy(), data.mocap_pos.copy(), data.mocap_quat.copy())}

    def renderer(self, name, seg=False):
        mujoco, model = self.c["mj"], self.c["model"]
        res = self.c["cameras"][name]["res"]
        key = (res["width"], res["height"], seg)
        if key not in self.rs:
            # segments drawn multisampled blend their ids at the edges, at times into one no geom has: one sample each
            keep = model.vis.quality.offsamples
            model.vis.quality.offsamples = 0 if seg else keep
            try:
                self.rs[key] = mujoco.Renderer(model, height=key[1], width=key[0])
            finally:
                model.vis.quality.offsamples = keep
        return self.rs[key]

    def hide(self, data, name) -> tuple:
        # the tag's pixels in the camera's view with the arm taken out, and how many of them the arm hides, on data's
        # kinematics: the view rendered as segments, with the arm and again with it moved behind the camera
        mujoco, model = self.c["mj"], self.c["model"]
        r, cam = self.renderer(name, seg=True), f"cell_{name}"
        r.enable_segmentation_rendering()
        try:
            r.update_scene(data, camera=cam, scene_option=self.opt)
            seg = r.render()
            k = model.camera(cam).id
            far = data.cam_xpos[k] + data.cam_xmat[k].reshape(3, 3)[:, 2] * FAR_M
            arm = set(self.arm.tolist())
            for i in range(r.scene.ngeom):
                g = r.scene.geoms[i]
                if g.objtype == mujoco.mjtObj.mjOBJ_GEOM and g.objid in arm:
                    g.pos[:] = far
            bare = r.render()
        finally:
            r.disable_segmentation_rendering()
        geom = int(mujoco.mjtObj.mjOBJ_GEOM)
        tag = (bare[..., 1] == geom) & (bare[..., 0] == self.tag)
        over = seg[tag]
        return int(tag.sum()), int(((over[:, 1] == geom) & np.isin(over[:, 0], self.arm)).sum())

    def occluded(self, d) -> tuple:
        # hide() for a decision after the fact, on the state its frame was captured at
        mujoco, model, kin = self.c["mj"], self.c["model"], self.kin
        kin.qpos[:], kin.mocap_pos[:], kin.mocap_quat[:] = d["state"]
        mujoco.mj_kinematics(model, kin)
        mujoco.mj_camlight(model, kin)
        return self.hide(kin, d["cam"])

    def read(self, frame, ticks=None, solve=True) -> dict:
        # what a decision knows from a frame: whether the block's tag is in it, by its ID; its corners, their centre and
        # the tag's px/cell, the black square's shortest side over its cells; and, solved for, the block's pose, the
        # arm's measured joints placing a camera that rides it
        t0 = time.perf_counter()
        name = frame["cam"]
        out = {"cam": name, "t": frame["t"], "seen": False, "block": None, "px_cell": 0.0, "centre_px": None,
               "hidden": frame["hidden_px"] > 0, "hidden_px": frame["hidden_px"], "tag_px": frame["tag_px"],
               "state": frame["state"]}
        for i, k in detect(self.det, frame["rgb"]):
            if i == self.c["block"]["tag_id"]:
                side = float(np.linalg.norm(k - np.roll(k, 1, axis=0), axis=1).min())
                out.update(seen=True, centre_px=centre(k), px_cell=side / self.c["block"]["cells"])
                if solve:
                    out["block"] = pose(self.c, name, k, self.eye(name, ticks))
                    out["seen"] = out["block"] is not None
                break
        self.read_s.append(time.perf_counter() - t0)
        return out


def next_frame(eyes, line, name) -> dict:
    # the camera's first frame after now: the scene stepped on as it stands, the line as commanded and the arm held
    # where its servos have it, until that frame is due on the camera's clock
    t, fps = eyes.c["data"].time, eyes.fps[name]
    eyes.next[name] = max(eyes.next[name], (math.floor(t * fps + 1e-6) + 1) / fps)
    while not eyes.due(name):
        S.step(eyes.c, line)
    return eyes.shoot(name, line.phase)


# The decisions the cell's logic calls. Each takes a frame, or the newest frame's read, and for a camera on the arm or
# a check against the arm, the arm's measured joint ticks; none reads the block's true pose. Each returns its answer
# with the tag's px/cell and whether the arm hides the tag in that frame.

def track(eyes, frame) -> dict:
    # Overhead tracking, every frame: the block's station along the path at the frame's capture, mm from the drive
    # end, the top run carrying it toward 0; whether it is in the stop zone; and the target to plan the pre-grasp on.
    c = eyes.c
    st = c["s"]["stop"]
    d = eyes.read(frame)
    d.update(station=None, zone=False, target=None)
    if d["seen"]:
        d["station"] = S.locate(c["u"], (np.linalg.inv(c["w"]) @ d["block"][:, 3])[:2])[0]
        d["zone"] = st["zone_from_mm"] <= d["station"] <= st["zone_to_mm"]
        d["target"] = upright(d["block"])
    return d


def trigger(c) -> float:
    # the station the block is taken forward to when the stop is commanded: the pick plus the line's coast on its ramp
    # down, so it comes to rest on the pick, the stop zone's middle. The study's trigger_mm adds the travel over its
    # worst frame-to-stop delay, which taking the block forward from the frame's capture now accounts for
    st = c["s"]["stop"]
    return st["pick_mm"] + st["coast_mm"]


def stop(c, d, now, v) -> dict:
    # The stop decision, run as often as the cell's logic runs: from the newest frame's read d, the block's station
    # taken forward from that frame's capture time to now at the line's commanded speed v, and whether it has reached
    # the trigger
    at = d["station"] - v * (now - d["t"])
    return {**d, "ahead": at, "passed": at <= trigger(c)}


def align(eyes, frame, ticks) -> dict:
    # Wrist alignment at pre-grasp, the arm still: the block's centre and yaw from the wrist camera, placed by forward
    # kinematics at the arm's measured joints. The target, upright at that centre and turned to the tag, replaces the
    # block's true pose in arm.plan.
    d = eyes.read(frame, ticks)
    d["target"] = upright(d["block"]) if d["seen"] else None
    return d


def grasped(eyes, frame, ticks, target) -> dict:
    # The grasp check, from the low camera at the lift: is the block in the jaws? The tag's centre read in the frame,
    # in pixels, against where a held block's tag centre lands, projected from the arm's measured joints. Held within
    # half the way from there to where the tag's centre lands for a block left on the chain at target, the pose the
    # grasp was planned on, the jaws lifted open without it. No pose is read.
    c = eyes.c
    face = U.shift(0.0, 0.0, c["cfg"]["block_mm"] / 2 + c["cfg"]["block"]["sticker_mm"])
    d = eyes.read(frame, solve=False)
    want = (eyes.body(ticks) @ eyes.held @ face)[:3, 3]
    d["want_px"] = eyes.project(frame["cam"], want)
    d["miss_px"] = eyes.project(frame["cam"], (target @ face)[:3, 3])
    d["limit_px"] = float(np.linalg.norm(d["want_px"] - d["miss_px"])) / 2
    d["off_px"] = float(np.linalg.norm(d["centre_px"] - d["want_px"])) if d["seen"] else math.inf
    d["held"] = d["off_px"] <= d["limit_px"]
    return d


def placed(eyes, frame) -> dict:
    # The place check, from the overhead with the arm home: the block within place_mm of the place point across the
    # chain and within place_deg of upright.
    bc = eyes.c["cfg"]["block"]
    d = eyes.read(frame)
    d["off_mm"] = d["tilt_deg"] = math.inf
    if d["seen"]:
        b = d["block"]
        d["off_mm"] = float(np.linalg.norm(b[:2, 3] - eyes.place[:2]))
        d["tilt_deg"] = math.degrees(math.acos(min(1.0, float(b[2, 2]))))
    d["placed"] = d["off_mm"] <= bc["place_mm"] and d["tilt_deg"] <= bc["place_deg"]
    return d


# Scoring, against the block's true pose: the selftest's only.

def truth(c) -> np.ndarray:
    return S.frame_of(c["data"], c["model"].body("block").id)


def station(c, t) -> float:
    return S.locate(c["u"], (np.linalg.inv(c["w"]) @ t[:, 3])[:2])[0]


def error(est, true) -> tuple:
    # mm between the centres, and deg between the rotations short of the cube's quarter turns about its vertical
    r = est[:3, :3].T @ true[:3, :3]
    deg = min(math.degrees(math.acos(float(np.clip((np.trace(r @ U.rot_z(90.0 * k)[:3, :3]) - 1.0) / 2.0, -1.0, 1.0))))
              for k in range(4))
    return float(np.linalg.norm(est[:3, 3] - true[:3, 3])), deg


def tools(c) -> tuple:
    # the arm's planning kit, as arm.plans builds it: the twin, a solver, the base's frame and the grasp found at the pick
    from sim.ik import Solver
    from sim.twin import BASE_BODY

    p0 = c["plans"][0][2]
    twin = p0["twin"]
    solver = Solver(twin)
    k = A.kin(c)
    base = S.frame_of(k["data"], k["model"].body("arm_" + BASE_BODY).id)
    return twin, solver, base, A.grasp(k, twin, solver, base, A.poses(c)[0][1]), p0


def staged(c, kit) -> dict:
    # Each decision on the scene posed by hand (scene.stage), at the pick and its 8 corners of the validator's offsets
    # and at the place and its corners: the overhead with the arm home and the block in the zone; the wrist camera at
    # the pre-grasp planned on the overhead's target; the low camera at the lift planned on the wrist's, the wrist
    # rolled square, the block where the jaws hold it, and again with the jaws lifted open, the block left on the
    # chain; and the overhead at the place. Each with the block's true pose, to score it.
    twin, solver, base, g, p0 = kit
    r = S.fresh(c)
    eyes = Eyes(r)
    rows = {"zone": [], "pre-grasp": [], "lift": [], "miss": [], "place": []}
    at_place = S.locate(c["u"], S.place_point(c["u"], c["s"]))[0]
    try:
        for (name, blk), (_, down) in zip(A.poses(c), A.poses(c, at_place)):
            S.stage(r, twin, p0["rest"], blk)
            z = track(eyes, eyes.shoot("bench"))
            rows["zone"].append((name, z, blk))
            if z["seen"]:
                q = A.plan(r, twin, solver, base, z["target"], g, p0)
                S.stage(r, twin, dict(q["moves"])["pre-grasp"], blk)
                a = align(eyes, eyes.shoot("wrist"), A.measured(r, twin, eyes.js))
                rows["pre-grasp"].append((name, a, blk))
                if a["seen"]:
                    # the jaw where the study's grasp has it on the block, not the closed tick its servo is told:
                    # staged there, it would close through the block and over its tag
                    lift = {**dict(A.plan(r, twin, solver, base, a["target"], g, p0)["moves"])["square"],
                            6: p0["study"][6]}
                    hold = eyes.body(lift) @ eyes.held
                    S.stage(r, twin, lift, hold)
                    d = grasped(eyes, eyes.shoot("low"), A.measured(r, twin, eyes.js), a["target"])
                    rows["lift"].append((name, d, hold))
                    S.stage(r, twin, {**lift, 6: A.opened(twin)}, blk)
                    d = grasped(eyes, eyes.shoot("low"), A.measured(r, twin, eyes.js), a["target"])
                    rows["miss"].append((name, d, blk))
            S.stage(r, twin, p0["rest"], down)
            rows["place"].append((name, placed(eyes, eyes.shoot("bench")), down))
    finally:
        eyes.close()
    return {"rows": rows, "render_s": eyes.render_s, "read_s": eyes.read_s}


def ride(c, at, rng) -> dict:
    # A ride stopped by vision, on fresh state: the block at rest on the chain at station at, the line commanded to
    # the study's speed and the overhead rendering at its rate. Each frame's read is in hand a delay after its capture
    # drawn from none to the study's capture and detection times; the stop decision runs every step on the newest
    # frame in hand, and the stop it commands reaches the line after the firmware's tick, drawn from none to the
    # study's. The whole frame-to-stop delay so runs from none to the study's delay_s. At rest, the overhead's next
    # frame reads the zone. The block's true pose only scores the ride.
    model, st = c["model"], c["s"]["stop"]
    r = S.fresh(c)
    data, dt = r["data"], model.opt.timestep
    S.put(r, at)
    line = S.Line(r)
    v = c["cfg"]["line"]["speed_mm_s"]
    line.command(v)
    eyes = Eyes(r)
    took, tick = st["capture_s"] + st["detect_s"], st["firmware_s"]
    # a ride the stop never reaches runs on through the zone: it is cut off at twice the time to the zone's far edge
    limit = 2.0 * (at - st["zone_from_mm"]) / v + S.REST_S
    pending, newest, told, stop_at, still = [], None, None, None, 0
    t0 = time.perf_counter()
    try:
        while still < round(S.REST_S / dt) and data.time < limit:
            now = data.time
            if eyes.due("bench"):
                d = track(eyes, eyes.shoot("bench", line.phase))
                pending.append((d["t"] + float(rng.uniform(0.0, took)), d))
            for d in [d for when, d in pending if when <= now + 1e-9]:
                if d["seen"] and (newest is None or d["t"] > newest["t"]):
                    newest = d
            pending = [(when, d) for when, d in pending if when > now + 1e-9]
            if told is None and newest is not None:
                s = stop(r, newest, now, v)
                if s["passed"]:
                    told = {**s, "now": now, "true": station(r, truth(r))}
                    stop_at = now + float(rng.uniform(0.0, tick))
            if stop_at is not None and line.target and now >= stop_at - 1e-9:
                line.command(0.0)
            S.step(r, line)
            still += stop_at is not None and line.speed == 0.0
        rest = track(eyes, next_frame(eyes, line, "bench"))
        wall = time.perf_counter() - t0
        return {"from": at, "told": told, "rest": rest, "rest_true": station(r, truth(r)),
                "sim_s": float(data.time), "wall_s": wall, "render_s": eyes.render_s, "read_s": eyes.read_s}
    finally:
        eyes.close()


def rides(c) -> list:
    # RIDES rides, each started LEAD_S at speed short of the trigger past the line's ramp up to speed, the starts
    # spread over one frame's travel so each meets the trigger at its own phase of the overhead's frame clock
    st, v = c["s"]["stop"], c["cfg"]["line"]["speed_mm_s"]
    rng = np.random.default_rng(SEED)
    first = trigger(c) + v * LEAD_S + st["coast_mm"]
    return [ride(c, first + k * v / rates(c)["bench"] / RIDES, rng) for k in range(RIDES)]


def cycle(c, kit, blk, grip=True) -> dict:
    # One cycle in physics on fresh state, every target from vision: the block at rest at blk, a frame in the cell in
    # mm, and the arm home. The overhead finds the block and the arm goes over it, jaws open; the wrist camera's target
    # replaces the block's pose for the grasp, which closes on it (grip) or comes up with the jaws still open, leaving
    # it on the chain; the low camera checks the grasp at the lift, the wrist rolled square. A held block is carried
    # across, set down and the arm goes home; the overhead checks the place, and again with the block set down OUT
    # times place_mm along the chain from the place point. The block's true pose only scores it.
    twin, solver, base, g, p0 = kit
    r = S.fresh(c)
    S.stage(r, twin, p0["rest"], blk)
    eyes = Eyes(r)
    line = S.Line(r)
    watch = A.Watch(r, [], 1)
    out = {"unsettled": []}
    try:
        out["zone"] = track(eyes, next_frame(eyes, line, "bench"))
        q = A.plan(r, twin, solver, base, out["zone"]["target"], g, p0)
        if not A.move(r, line, twin, "pre-grasp", dict(q["moves"])["pre-grasp"], watch)["settled"]:
            out["unsettled"].append("pre-grasp")
        out["pre-grasp"] = align(eyes, next_frame(eyes, line, "wrist"), A.measured(r, twin, eyes.js))
        target = out["pre-grasp"]["target"]
        out["aim"] = error(target, truth(r))
        q = A.plan(r, twin, solver, base, target, g, p0)
        moves = [(n, t) for n, t in q["moves"] if n != "pre-grasp"]
        if not grip:
            wide = A.opened(twin)
            moves = [("grasp", dict(moves)["grasp"])] + [(n, {**dict(moves)[n], 6: wide})
                                                          for n in ("lift", "square")]
        for name, ticks in moves:
            if not A.move(r, line, twin, name, ticks, watch, q["jaw"].get(name) if grip else None)["settled"]:
                out["unsettled"].append(name)
            if name == "square":
                out["lift"] = grasped(eyes, next_frame(eyes, line, "low"), A.measured(r, twin, eyes.js), target)
                if not out["lift"]["held"]:
                    break
        if grip and out["lift"]["held"]:
            out["place"] = placed(eyes, next_frame(eyes, line, "bench"))
            out["place_true"] = float(np.linalg.norm(truth(r)[:2, 3] - eyes.place[:2]))
            at_place = S.locate(c["u"], S.place_point(c["u"], c["s"]))[0]
            S.put(r, at_place + OUT * c["cfg"]["block"]["place_mm"])
            out["off"] = placed(eyes, next_frame(eyes, line, "bench"))
            out["off_true"] = float(np.linalg.norm(truth(r)[:2, 3] - eyes.place[:2]))
        out.update(render_s=eyes.render_s, read_s=eyes.read_s)
        return out
    finally:
        eyes.close()


def checks(c) -> list:
    t0 = time.perf_counter()
    kit = tools(c)
    bc, st, cfg = c["cfg"]["block"], c["s"]["stop"], c["cfg"]
    floor, fps = cfg["cameras"]["floor_px_per_cell"], rates(c)
    margin = bc["jaw_margin_mm"]
    s = staged(c, kit)
    out = []
    # the tolerance each pose a decision reads serves, which the block's centre must be read within: the stop zone's
    # half length, the jaws' margin at the grasp and place_mm; the wrist's well under it, SHARE of it
    serves = {"zone": ("bench", st["zone_mm"] / 2, 1.0, "half the stop zone"),
              "pre-grasp": ("wrist", margin, SHARE, "the jaw margin"),
              "place": ("bench", bc["place_mm"], 1.0, "place_mm")}
    # every decision's frame, and whether that decision reads a pose from it
    moments = []
    for key, (cam, tol, share, why) in serves.items():
        rows = s["rows"][key]
        seen = [(n, d, t) for n, d, t in rows if d["seen"]]
        errs = [(error(d["block"], t), n) for n, d, t in seen]
        mm = max(errs, key=lambda e: e[0][0]) if errs else ((math.inf, math.inf), "none")
        deg = max(errs, key=lambda e: e[0][1]) if errs else ((math.inf, math.inf), "none")
        moments += [(f"{key} at {n}", d, True) for n, d, _ in rows]
        out.append((f"vision, {key} ({cam}, {fps[cam]:g} frames/s): {len(seen)} of 9 poses read (the "
                    f"{'place point' if key == 'place' else 'pick'} and its 8 corners, {cfg['offsets']['along_mm']:g} mm "
                    f"along and across, {cfg['offsets']['yaw_deg']:g} deg); worst error against the true pose "
                    f"{mm[0][0]:.2f} mm (at {mm[1]}) and {deg[0][1]:.2f} deg (at {deg[1]}); limit "
                    f"{share * tol:.2f} mm, " + (f"{share:g} of {why}, {tol:g}" if share < 1 else why),
                    len(seen) == 9 and mm[0][0] <= share * tol))
    good = [(d["limit_px"] - d["off_px"], n, d) for n, d, _ in s["rows"]["lift"]]
    bad = [(d["off_px"] - d["limit_px"], n, d) for n, d, _ in s["rows"]["miss"]]
    moments += [(f"lift at {n}", d, False) for _, n, d in good]
    least = min(good, key=lambda x: x[0]) if good else (-math.inf, "none", None)
    least_miss = min(bad, key=lambda x: x[0]) if bad else (-math.inf, "none", None)
    out.append((f"grasp check, low at the lift ({fps['low']:g} frames/s), in pixels: the tag's centre read against the "
                f"held block's, projected from the arm's measured joints, held within half the way to a block left on "
                f"the chain where the grasp was planned. Held at {sum(d['held'] for _, _, d in good)} of 9 poses, "
                f"margins " + ", ".join(f"{m:.1f}" + (f" ({d['hidden_px']} of {d['tag_px']} px hidden)"
                                                      if d["hidden"] else "") for m, _, d in good) +
                f" px against thresholds of {min(d['limit_px'] for _, _, d in good):.1f} to "
                f"{max(d['limit_px'] for _, _, d in good):.1f} px, least {least[0]:.1f} px at {least[1]}; the jaws "
                f"lifted open, the block left on the chain: not held at {sum(not d['held'] for _, _, d in bad)} of 9, "
                f"least margin {least_miss[0]:.1f} px at {least_miss[1]}",
                len(good) == 9 and least[0] > 0 and len(bad) == 9 and least_miss[0] > 0))
    rs = rides(c)
    rest = [x["rest_true"] for x in rs]
    worst = max(rs, key=lambda x: abs(x["rest_true"] - st["pick_mm"]))
    edge = min(min(x - st["zone_from_mm"], st["zone_to_mm"] - x) for x in rest)
    fired = [x["told"] for x in rs if x["told"]]
    rest_read = [abs(x["rest"]["station"] - x["rest_true"]) for x in rs if x["rest"]["seen"]]
    v = cfg["line"]["speed_mm_s"]
    took = st["capture_s"] + st["detect_s"]
    ok = len(fired) == RIDES and len(rest_read) == RIDES and all(x["rest"]["zone"] for x in rs) and edge >= 0
    out.append((f"{RIDES} rides stopped by vision, from {rs[0]['from']:.1f} to {rs[-1]['from']:.1f} mm, the overhead at "
                f"{fps['bench']:g} frames/s; each frame in hand 0 to {1000 * took:.0f} ms after its capture and the stop "
                f"reaching the line 0 to {1000 * st['firmware_s']:.0f} ms after it is commanded, drawn at random (seed "
                f"{SEED}): the stop fires when the newest frame's station, taken forward from its capture at {v:g} mm/s, "
                f"reaches {trigger(c):.2f} mm (the pick plus the {st['coast_mm']:g} mm coast), the block then within "
                + (f"{max(abs(x['ahead'] - x['true']) for x in fired):.2f} mm of that" if fired else "NOTHING") +
                f"; they come to rest at {min(rest):.2f} to {max(rest):.2f} mm, the worst {worst['rest_true']:.2f} mm, "
                f"{edge:.2f} mm inside the zone ({st['zone_from_mm']:.2f} to {st['zone_to_mm']:.2f}), read within "
                + (f"{max(rest_read):.2f} mm" if rest_read else "NOTHING") +
                f"; a ride is {np.mean([x['sim_s'] for x in rs]):.1f} s of sim in "
                f"{np.mean([x['wall_s'] for x in rs]):.1f} s wall, render "
                f"{1000 * np.mean([t for x in rs for t in x['render_s']]):.0f} ms and read "
                f"{1000 * np.mean([t for x in rs for t in x['read_s']]):.0f} ms a frame", ok))
    moments += [(f"ride {k + 1}'s stop", x["told"], True) for k, x in enumerate(rs) if x["told"]]
    moments += [(f"ride {k + 1}'s rest", x["rest"], True) for k, x in enumerate(rs)]
    _, centre_blk = A.poses(c)[0]
    real, miss = cycle(c, kit, centre_blk), cycle(c, kit, centre_blk, grip=False)
    moments += [(f"{k} in the cycle", real[k], k != "lift") for k in ("zone", "pre-grasp", "lift", "place") if k in real]
    lf, ml = real["lift"], miss["lift"]
    ok = lf["held"] and not ml["held"] and not real["unsettled"]
    out.append((f"grasp check in the cycle, in physics on vision's targets (the wrist's {real['aim'][0]:.2f} mm, "
                f"{real['aim'][1]:.2f} deg off the block; moves that did not settle: "
                f"{', '.join(real['unsettled']) or 'none'}): it reads {'held' if lf['held'] else 'NOT held'}, the tag "
                f"{lf['off_px']:.1f} px from the held block's (threshold {lf['limit_px']:.1f} px); the jaws lifted open, "
                f"the block left on the chain, it reads {'HELD' if ml['held'] else 'not held'} ("
                + (f"{ml['off_px']:.1f} px off" if ml["seen"] else "tag not seen") + ")", bool(ok)))
    pl, off = real.get("place"), real.get("off")
    ok = pl is not None and pl["placed"] and off is not None and not off["placed"]
    out.append((f"place check, overhead with the arm home: the real place reads "
                + (f"{'placed' if pl['placed'] else 'NOT placed'}, {pl['off_mm']:.2f} mm and {pl['tilt_deg']:.2f} deg "
                   f"(truly {real['place_true']:.2f} mm; limits {bc['place_mm']:g}, {bc['place_deg']:g}); set down "
                   f"{OUT * bc['place_mm']:g} mm along the chain from the place point (truly {real['off_true']:.2f} mm) "
                   f"it reads {'PLACED' if off['placed'] else 'not placed'}, {off['off_mm']:.2f} mm"
                   if pl and off else "NOTHING, the cycle did not reach the place"), ok))
    low = {}
    for _, d, _ in moments:
        low[d["cam"]] = min(low.get(d["cam"], math.inf), d["px_cell"])
    hidden = [n for n, d, solved in moments if d["hidden"] and solved]
    partly = [n for n, d, solved in moments if d["hidden"] and not solved]
    unseen = [n for n, d, _ in moments if not d["seen"]]
    render = s["render_s"] + [t for x in rs for t in x["render_s"]] + real["render_s"] + miss["render_s"]
    sizes = sorted({f"{cam['res']['width']}x{cam['res']['height']}" for cam in c["cameras"].values()})
    out.append((f"every decision's frame ({len(moments)}): px/cell at least "
                + ", ".join(f"{k} {v:.1f}" for k, v in sorted(low.items())) + f" (floor {floor:g}); the arm hides the tag "
                f"at {', '.join(hidden) or 'none'} of those that read a pose, and part of it at {len(partly)} of the "
                f"grasp check's (its margins above); unread at {', '.join(unseen) or 'none'}; {len(render)} frames "
                f"rendered at {', '.join(sizes)} in {1000 * np.mean(render):.0f} ms each (worst "
                f"{1000 * max(render):.0f}), the image and two segmentation passes for what the arm hides; vision's "
                f"checks took {time.perf_counter() - t0:.0f} s",
                min(low.values()) >= floor and not hidden and not unseen))
    return out
