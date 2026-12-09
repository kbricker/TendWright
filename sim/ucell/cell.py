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

from orchestrator.fsm import StateMachine, Transition  # noqa: E402
from sim.ucell import arm as A  # noqa: E402
from sim.ucell import scene as S  # noqa: E402
from sim.ucell import vision as V  # noqa: E402

ACTIVE = ("RUN", "STOP", "PICK", "SWING", "PLACE", "HOME", "VERIFY")
LOOKS = ("start", "stop", "rest", "align", "grasp", "place")  # a cycle's decisions, each on a camera's frame
CYCLES = 10  # the validator's cycles in a row by default (plan 1480)


class Cell(StateMachine):
    # The U cell's logic, on scene state of its own (scene.fresh): the line carries the block round the U to the stop
    # zone, the arm picks it there, carries it across and sets it down on the place point, goes home, and the line
    # carries it round again. The line, the cameras and the arm step together in sim time, and every decision is
    # vision's, the arm's measured joints' or holding()'s; the block's true pose is never read. Every wait has a
    # deadline from the layout, the study or the bench, and a fault: FAULT stops the line, records why and is never
    # left.
    #
    # orchestrator/cell_fsm.py's hooks are its work, chained from one fire; here each state's work is its do_ method,
    # which the runner calls and fires the outcome of, because the loop runs cycle after cycle (chained hooks would
    # nest one call deeper every state) and the base enters INITIAL's hook as it is built. on_enter_FAULT is the one
    # hook: it stops the line.
    #
    # A frame is in hand a delay after its capture, and a line command reaches the line a delay after it is sent,
    # each drawn from rng between none and the study's: the frame's capture and its camera's detection period, and the
    # firmware's tick. Only the cameras a state is waiting on render. at(cell, moment) is called at each state's entry
    # and each arm move's start, frame(cell) after every physics step, and say(text) with each transition.
    STATES = (*ACTIVE, "FAULT")
    INITIAL = "RUN"
    TRANSITIONS = (
        Transition("stop", "RUN", "STOP"),
        Transition("rest", "STOP", "PICK"),
        Transition("picked", "PICK", "SWING"),
        Transition("swung", "SWING", "PLACE"),
        Transition("placed", "PLACE", "HOME"),
        Transition("homed", "HOME", "VERIFY"),
        Transition("verified", "VERIFY", "RUN"),
        *(Transition("fault", s, "FAULT") for s in ACTIVE),
    )
    ABSORBING = ("FAULT",)

    def __init__(self, r, kit, rng, eyes=None, line=None, at=None, frame=None, say=None):
        from hardware.bench.motion import SETTLE_TOL_TICKS

        self.r, self.kit, self.rng, self.data = r, kit, rng, r["data"]
        self.eyes = eyes if eyes is not None else V.Eyes(r, occlusion=False)
        self.line = line if line is not None else S.Line(r)
        self.at, self.frame, self.say = at, frame, say
        cfg, st = r["cfg"], r["s"]["stop"]
        self.st, self.v, self.tol = st, cfg["line"]["speed_mm_s"], SETTLE_TOL_TICKS
        self.fps, self.missed = V.rates(r), cfg["line"]["missed_frames"]
        self.took = {n: st["capture_s"] + 1.0 / f for n, f in self.fps.items()}
        # the oldest sighting the stop may fall due on: the study's frames, one of them missed, and the newest's delay
        self.fresh = (1 + self.missed) / self.fps["bench"] + self.took["bench"]
        # the line's stop: the firmware's tick and the coast down its ramp, then two frames that agree, one missed
        self.rest_s = (st["firmware_s"] + self.v / cfg["line"]["ramp_mm_s2"] + (2 + self.missed) / self.fps["bench"]
                       + self.took["bench"])
        # RUN's tolerance past the line's time to carry the block to the stop and its ramp up: the first sighting's
        # delay in hand and the start's to the line, and the block off the line's speed by as much as the study's ride
        # allows, half the stop zone at speed
        self.ramp, self.due = cfg["line"]["ramp_mm_s2"], math.inf
        self.late = self.took["bench"] + st["firmware_s"] + st["zone_mm"] / 2 / self.v
        self.js = A.joints(r)
        self.watched, self.pending, self.orders = set(), [], []
        self.log, self.why, self.rest, self.target, self.plan = [], None, None, None, None
        # each decision's name and what it read, its frame's capture state with it, for the validator's score
        self.decisions = []
        super().__init__()

    def now(self) -> float:
        return float(self.data.time)

    def tell(self, mm_s) -> None:
        self.orders.append((self.now() + float(self.rng.uniform(0.0, self.st["firmware_s"])), mm_s))

    def watch(self, *names) -> None:
        # the cameras that render, each from its next tick; one no longer watched drops its frames in flight
        t = self.now()
        for n in set(names) - self.watched:
            self.eyes.next[n] = max(self.eyes.next[n], (math.floor(t * self.fps[n] + 1e-6) + 1) / self.fps[n])
        self.watched = set(names)
        self.pending = [(w, f) for w, f in self.pending if f["cam"] in self.watched]

    def __call__(self) -> None:
        # after each physics step, the line's own or an arm move's (arm.move calls its watch so): the line commands
        # that have reached it, and a frame from each watched camera that is due
        t = self.now()
        for _, mm_s in sorted(o for o in self.orders if o[0] <= t + 1e-9):
            self.line.command(mm_s)
        self.orders = [o for o in self.orders if o[0] > t + 1e-9]
        for n in sorted(self.watched):
            if self.eyes.due(n):
                f = self.eyes.shoot(n, self.line.phase)
                self.pending.append((f["t"] + float(self.rng.uniform(0.0, self.took[n])), f))
        if self.frame is not None:
            self.frame(self)

    def begin(self, name) -> None:
        if self.at is not None:
            self.at(self, name)

    def tick(self) -> None:
        S.step(self.r, self.line)
        self()

    def ready(self, name) -> list:
        t = self.now()
        got = [f for w, f in self.pending if f["cam"] == name and w <= t + 1e-9]
        self.pending = [(w, f) for w, f in self.pending if not (f["cam"] == name and w <= t + 1e-9)]
        return sorted(got, key=lambda f: f["t"])

    def look(self, name, decide, what) -> dict:
        # a decision on the camera's frames as they come in hand: the first that sees the block, or the last of the
        # study's frames, one of them missed, that do not
        was = set(self.watched)
        self.watch(*was, name)
        n = 0
        try:
            while True:
                for f in self.ready(name):
                    d, n = decide(f), n + 1
                    if d["seen"] or n > self.missed:
                        self.decisions.append((what, d))
                        return d
                self.tick()
        finally:
            self.watch(*was)

    def move(self, name, q) -> dict:
        return A.move(self.r, self.line, self.kit[0], name, dict(q["moves"])[name], self, q["jaw"].get(name))

    def moves(self, names, q, what) -> tuple | None:
        for name in names:
            m = self.move(name, q)
            if not m["settled"]:
                return self.fault(f"the {name} did not settle{what.get(name, '')}: {m['err']} ticks off after "
                                  f"{m['s']:.2f} s (the bench's deadline, {m['limit']:.2f} s)")
        return None

    def measured(self) -> dict:
        return A.measured(self.r, self.kit[0], self.js)

    @staticmethod
    def fault(why) -> tuple:
        return "fault", why

    def past(self, d) -> tuple | None:
        if d["seen"] and d["station"] < self.st["zone_from_mm"]:
            return self.fault(f"the block is seen past the zone, at {d['station']:.1f} mm (the zone ends at "
                              f"{self.st['zone_from_mm']:.1f})")
        return None

    def do_RUN(self) -> tuple:
        # The overhead sees the block before the line starts. Then every frame in hand is tracked, and the stop is
        # taken from the newest sighting carried forward at the commanded speed (vision.stop). Out of the overhead's
        # view, or with it blinded, that sighting only ages, so the stop still falls due before the block reaches the
        # zone, and then on a sighting too old for the stop to stand on: the cell faults there instead, which stops the
        # line as the stop would have. Past RUN's deadline, from the first sighting, the line has not carried the block
        # to the stop, a chain jammed or a motor stalled, and the cell faults.
        d = self.look("bench", lambda f: V.track(self.eyes, f), "start")
        if not d["seen"]:
            return self.fault(f"the overhead does not see the block to start the line ({1 + self.missed} frames)")
        if (out := self.past(d)) is not None:
            return out
        newest = first = d
        trig = V.trigger(self.r)
        self.due = first["t"] + (first["station"] - trig) / self.v + self.v / self.ramp + self.late
        self.watch("bench")
        self.tell(self.v)
        while True:
            self.tick()
            for d in (V.track(self.eyes, f) for f in self.ready("bench")):
                if (out := self.past(d)) is not None:
                    return out
                if d["seen"] and d["t"] > newest["t"]:
                    newest = d
            s = V.stop(self.r, newest, self.now(), self.v)
            if s["passed"]:
                age = self.now() - newest["t"]
                if age > self.fresh:
                    return self.fault(f"the overhead lost the block: the stop fell due on its sighting at "
                                      f"{newest['station']:.1f} mm, {age:.2f} s old (limit {self.fresh:.2f} s)")
                self.tell(0.0)
                self.decisions.append(("stop", newest))
                return "stop", f"the block {s['ahead']:.1f} mm from the drive end by its sighting {age:.2f} s ago"
            if self.now() > self.due:
                return self.fault(f"the block is not at the stop by RUN's deadline, {self.due - first['t']:.2f} s from "
                                  f"its first sighting: {first['station'] - trig:.1f} mm at {self.v:g} mm/s, "
                                  f"{self.v / self.ramp:.2f} s of ramp and {self.late:.2f} s late; last seen at "
                                  f"{newest['station']:.1f} mm")

    def do_STOP(self) -> tuple:
        # the block at rest in the zone: two frames in a row that read it in the zone within a pixel of each other
        end, prev = self.now() + self.rest_s, None
        mm = self.r["cfg"]["block"]["tag_mm"] / self.r["block"]["cells"]
        while self.now() < end:
            self.tick()
            for d in (V.track(self.eyes, f) for f in self.ready("bench")):
                if (out := self.past(d)) is not None:
                    return out
                if not d["seen"]:
                    continue
                if prev is not None and d["zone"] and abs(d["station"] - prev["station"]) <= mm / d["px_cell"]:
                    self.rest = d
                    self.decisions.append(("rest", d))
                    return "rest", f"at rest at {d['station']:.2f} mm"
                prev = d
        return self.fault(f"the overhead did not see the block at rest in the zone within {self.rest_s:.2f} s of "
                          f"the stop" + (f"; last seen at {prev['station']:.1f} mm" if prev else "; not seen"))

    def do_PICK(self) -> tuple:
        twin, solver, base, g, p0 = self.kit
        self.watch()
        q = A.plan(self.r, twin, solver, base, self.rest["target"], g, p0)
        if (out := self.moves(["pre-grasp"], q, {})) is not None:
            return out
        a = self.look("wrist", lambda f: V.align(self.eyes, f, self.measured()), "align")
        if not a["seen"]:
            return self.fault(f"the wrist camera does not see the block at the pre-grasp ({1 + self.missed} frames)")
        self.target = a["target"]
        q = A.plan(self.r, twin, solver, base, self.target, g, p0)
        if (out := self.moves(["grasp"], q, {"grasp": " at grasp height, the jaw may have landed on the block"})
                ) is not None:
            return out
        if (out := self.moves(["close"], q, {})) is not None:
            return out
        jaw = self.measured()[6]
        if not A.holding(twin, jaw):
            return self.fault(f"the grasp does not hold: the jaw closed to {abs(jaw - A.closed(twin))} ticks from "
                              f"fully closed (held is more than {self.tol})")
        if (out := self.moves(["lift", "square"], q, {})) is not None:
            return out
        d = self.look("low", lambda f: V.grasped(self.eyes, f, self.measured(), self.target), "grasp")
        if not d["held"]:
            return self.fault("the grasp does not hold: the low camera " + (
                f"reads the tag {d['off_px']:.1f} px from the held block's (limit {d['limit_px']:.1f})"
                if d["seen"] else "does not see the tag"))
        self.plan = q
        return "picked", f"held, the tag {d['off_px']:.1f} px from the held block's (limit {d['limit_px']:.1f})"

    def do_SWING(self) -> tuple:
        return self.moves(["swing"], self.plan, {}) or ("swung", "")

    def do_PLACE(self) -> tuple:
        return self.moves(["place", "open", "retreat"], self.plan, {}) or ("placed", "")

    def do_HOME(self) -> tuple:
        return self.moves(["lower", "home"], self.plan, {}) or ("homed", "")

    def do_VERIFY(self) -> tuple:
        rest, now = self.plan["rest"], self.measured()
        i = max(self.js, key=lambda j: abs(now[j] - rest[j]))
        if abs(now[i] - rest[i]) > self.tol:
            return self.fault(f"the arm is not home: joint {i} is {abs(now[i] - rest[i])} ticks off its rest "
                              f"(tolerance {self.tol})")
        d = self.look("bench", lambda f: V.placed(self.eyes, f), "place")
        bc = self.r["cfg"]["block"]
        if not d["placed"]:
            return self.fault("the place is outside tolerance: " + (
                f"{d['off_mm']:.2f} mm off the place point and {d['tilt_deg']:.2f} deg off upright (limits "
                f"{bc['place_mm']:g} mm, {bc['place_deg']:g} deg)" if d["seen"] else "the overhead does not see it"))
        return "verified", f"placed {d['off_mm']:.2f} mm off the place point, {d['tilt_deg']:.2f} deg off upright"

    def on_enter_FAULT(self, reason="", **_) -> None:
        self.why = reason
        self.tell(0.0)

    def run(self, until=None) -> None:
        # each state's work, its outcome fired, until FAULT or until(cell) says so after a transition
        while self.state != "FAULT":
            source = self.state
            event, note = getattr(self, f"do_{source}")()
            if event == "fault":
                self.fire(event, reason=f"{source}: {note}")
            else:
                self.fire(event)
            self.log.append((self.now(), source, self.state))
            if self.say is not None:
                self.say(f"[{self.now():8.2f} s] {source} -> {self.state}" + (f": {note}" if note else ""))
            if self.at is not None:
                self.at(self, self.state)
            if until is not None and until(self):
                return

    def settle(self) -> None:
        # after a fault: the line's stop reaching it and its coast down the ramp, then the block's REST_S
        self.watch()
        end = self.now() + self.st["firmware_s"] + self.v / self.r["cfg"]["line"]["ramp_mm_s2"] + S.REST_S
        while self.now() < end:
            self.tick()


class Blind(V.Eyes):
    # the overhead blinded from sim time when on: its frames come through black. The first black frame records where
    # the block truly was and whether the overhead would have seen it there
    def __init__(self, c, when):
        super().__init__(c, occlusion=False)
        self.when, self.hit = when, None

    def shoot(self, name, phase=None) -> dict:
        f = super().shoot(name, phase)
        if name == "bench" and f["t"] >= self.when - 1e-9:
            if self.hit is None:
                self.hit = {"t": f["t"], "station": V.station(self.c, V.truth(self.c)),
                            "would": V.track(self, f)["seen"]}
            f["rgb"] = np.zeros_like(f["rgb"])
        return f


class Jammed(S.Line):
    # the chain jammed: told to run, the line never moves
    def command(self, mm_s) -> None:
        super().command(mm_s)
        self.target = 0.0


class Deaf(S.Line):
    # the line's first stop command lost on its way to the motor
    lost = False

    def command(self, mm_s) -> None:
        if mm_s == 0.0 and not self.lost:
            self.lost = True
            return
        super().command(mm_s)


def trial(c, kit, at, seed, eyes=None, line=None, poke=None, until=None) -> dict:
    # the cell on fresh state from the block at rest on the chain at station at and the arm home, until FAULT or
    # until(cell); after a fault, until the line has stopped and the block come to rest. The block's true pose only
    # scores it
    r = S.fresh(c)
    S.put(r, at)
    e = eyes(r) if eyes else V.Eyes(r, occlusion=False)
    cell = Cell(r, kit, np.random.default_rng(seed), eyes=e, line=line(r) if line else None, at=poke)
    t0 = time.perf_counter()
    try:
        cell.run(until)
        if cell.state == "FAULT":
            cell.settle()
    finally:
        e.close()
    st = V.station(r, V.truth(r))
    return {"cell": cell, "r": r, "eyes": e, "station": st, "margin": st - c["s"]["stop"]["block_half_mm"],
            "sim_s": cell.now(), "wall_s": time.perf_counter() - t0, "speed": cell.line.speed}


class Truth:
    # The validator's score of each cycle, from the line's start to the next, or to FAULT, on the scene's true state,
    # which the cell never reads: kept through the cell's hooks, at(cell, moment) at each state's entry and each arm
    # move's start, step(cell) after every physics step. The block is in the jaws while both pads touch it; it rides
    # them from the lift's start to the open's. The off-chain check applies only outside the grip, from a pad's first
    # touch on the close until the pads let go at the place: a tip in the jaws' push is the grasp at work, and the
    # carry and the place judge the grasp.
    def __init__(self, c):
        from sim.twin import BASE_BODY

        model = c["model"]
        body = [model.body(model.geom_bodyid[g]).name for g in range(model.ngeom)]

        def mask(ids):
            m = np.zeros(model.ngeom, bool)
            m[list(ids)] = True
            return m

        self.c = c
        self.arm = mask(g for g in range(model.ngeom) if body[g].startswith("arm_"))
        self.pad = mask(g for g in range(model.ngeom) if self.arm[g] and model.geom(g).name.startswith("pad_"))
        self.base = mask(g for g in range(model.ngeom) if body[g] == "arm_" + BASE_BODY)
        self.mount = mask(model.geom(n).id for n in c["solid"])
        b = c["cfg"]["block_mm"]
        # Out of the jaws the block is on the chain by the ride check's own measure (scene.moving): its centre within
        # MOVE_MM of resting on the links, tilted under TILT_DEG, and its footprint on them at any yaw. A step with it
        # touching nothing is no measure: riding the links it floats clear of them for a step at a time, by 0.04 mm.
        self.rest, self.lat = c["u"]["chain_top"] + b / 2, (c["u"]["link"]["hi"][1] - c["u"]["link"]["lo"][1]
                                                              - b * math.sqrt(2)) / 2
        self.to_kit = np.linalg.inv(c["w"])
        self.blk, self.dof = model.geom("block").id, model.jnt_dofadr[model.joint("block").id]
        self.floor = c["cfg"]["cameras"]["floor_px_per_cell"]
        self.cycles, self.moment, self.on, self.t = [], None, False, 0.0
        self.k = self.blank()

    @staticmethod
    def blank() -> dict:
        return {"riding": False, "ride": 0, "loose": 0, "grip": False, "off": 0, "far": np.zeros(3),
                "touch": Counter()}

    def step(self, cell) -> None:
        n = cell.data.ncon
        g1, g2 = cell.data.contact.geom1[:n], cell.data.contact.geom2[:n]
        b1, b2 = g1 == self.blk, g2 == self.blk
        other = np.where(b1, g2, g1)[b1 | b2]
        held, touch = np.unique(other[self.pad[other]]).size == 2, bool(self.pad[other].any())
        blk = V.truth(self.c)
        p = self.to_kit @ blk[:, 3]
        far = (abs(p[2] - self.rest), math.degrees(math.acos(min(1.0, float(blk[2, 2])))),
               abs(S.locate(self.c["u"], p[:2])[1]))
        self.on = far[0] <= S.MOVE_MM and far[1] < S.TILT_DEG and far[2] <= self.lat
        k = self.k
        if k["riding"]:
            k["ride"] += 1
            k["loose"] += not held
        if self.moment == "close" and touch:
            k["grip"] = True
        elif k["grip"] and k["ride"] and not k["riding"] and not touch:  # the ride over, the open begun, let go
            k["grip"] = False
        if not k["grip"]:
            k["off"] += not self.on
            k["far"] = np.maximum(k["far"], far)
        bad = (self.arm[g1] | self.arm[g2]) & ~((self.pad[g1] & b2) | (self.pad[g2] & b1)
                                                | (self.base[g1] & self.mount[g2]) | (self.base[g2] & self.mount[g1]))
        for i in np.flatnonzero(bad):
            k["touch"][(self.moment, *sorted((A.who(self.c, int(g1[i])), A.who(self.c, int(g2[i])))))] += 1

    def at(self, cell, moment) -> None:
        self.moment, k = moment, self.k
        if moment in ("lift", "open"):
            k["riding"] = moment == "lift"
        elif moment == "PICK":
            k["rest"] = (V.station(cell.r, V.truth(cell.r)),
                         float(np.linalg.norm(cell.data.qvel[self.dof:self.dof + 3])) * 1000.0, cell.line.speed)
        elif moment == "VERIFY":
            blk = V.truth(cell.r)
            k["placed"] = (float(np.linalg.norm(blk[:2, 3] - cell.eyes.place[:2])),
                           math.degrees(math.acos(min(1.0, float(blk[2, 2])))), self.on)
        elif moment in ("RUN", "FAULT"):
            self.score(cell)

    def score(self, cell) -> None:
        k, st, bc = self.k, self.c["s"]["stop"], self.c["cfg"]["block"]
        looks = [(what, d["px_cell"], *cell.eyes.occluded(d)) for what, d in cell.decisions]
        cell.decisions.clear()
        rest, placed = k.get("rest"), k.get("placed")
        ok = (cell.state != "FAULT"
              and rest is not None and st["zone_from_mm"] <= rest[0] <= st["zone_to_mm"] and rest[1] < S.REST_MM_S
              and rest[2] == 0.0
              and k["ride"] > 0 and k["loose"] == 0
              and placed is not None and placed[0] <= bc["place_mm"] and placed[1] <= bc["place_deg"] and placed[2]
              and not k["touch"] and k["off"] == 0
              and sorted(w for w, *_ in looks) == sorted(LOOKS)
              and all(px >= self.floor and hid == 0 for _, px, _, hid in looks))
        self.cycles.append(ok)
        print(f"cycle {len(self.cycles)}: {'PASS' if ok else 'FAIL'}: "
              + (f"at rest at {rest[0]:.2f} mm (zone {st['zone_from_mm']:.2f} to {st['zone_to_mm']:.2f}), "
                 f"{rest[1]:.4f} mm/s (limit {S.REST_MM_S:g}), the line at {rest[2]:g} mm/s; "
                 if rest else "never at rest; ")
              + f"in the jaws {k['ride']} steps, {k['loose']} of them not held by both pads; "
              + (f"set down {placed[0]:.2f} mm off the place point, {placed[1]:.2f} deg off upright (limits "
                 f"{bc['place_mm']:g}, {bc['place_deg']:g}), {'on' if placed[2] else 'OFF'} the chain; " if placed
                 else "never set down; ")
              + "the arm touches " + (", ".join(f"{a}/{b} at {m} {n} steps" for (m, a, b), n in k["touch"].items())
                                      or "only the block, by its pads")
              + f"; out of the jaws, off the chain {k['off']} steps, at worst {k['far'][0]:.3f} mm off its rest "
              f"height, {k['far'][1]:.2f} deg tilted, {k['far'][2]:.2f} mm off the centre line (limits "
              f"{S.MOVE_MM:g}, {S.TILT_DEG:g}, {self.lat:.2f}); px/cell (tag px hidden of shown, floor "
              f"{self.floor:g}): " + ", ".join(f"{w} {px:.2f} ({hid} of {shown})" for w, px, shown, hid in looks)
              + f"; {cell.now() - self.t:.1f} s of sim" + (f"; {cell.why}" if cell.state == "FAULT" else ""),
              flush=True)
        self.k, self.t = self.blank(), cell.now()


def validate(c, cycles=CYCLES) -> int:
    # Plan 1480's validator, on one fresh build c: the block set on the place point at a random offset drawn from
    # V.SEED, along and across the chain and turned, within the layout's offsets, the arm home; then that many cycles
    # of the cell's loop in a row, unaided, each scored by Truth. A line a cycle, then the verdict: 1 on any FAIL
    from cad.ke50 import u_desk as U

    t0 = time.perf_counter()
    kit = V.tools(c)
    rng = np.random.default_rng(V.SEED)
    u, o, b = c["u"], c["cfg"]["offsets"], c["cfg"]["block_mm"]
    xy, along = U.at(u["segs"], S.locate(u, S.place_point(u, c["s"]))[0])
    a, x, y = rng.uniform(-1.0, 1.0, 3) * (o["along_mm"], o["across_mm"], o["yaw_deg"])
    r = S.fresh(c)
    S.stage(r, kit[0], {}, c["w"] @ U.shift(*(xy + a * along + x * np.array([-along[1], along[0]])),
                                            u["chain_top"] + b / 2) @ U.rot_z(S.heading(-along) + y))
    truth = Truth(r)
    cell = Cell(r, kit, rng, at=truth.at, frame=truth.step)
    print(f"validate: {cycles} cycles, the block set on the place point {a:+.2f} mm along the chain, {x:+.2f} mm "
          f"across, turned {y:+.2f} deg (seed {V.SEED})", flush=True)
    try:
        cell.run(lambda _: len(truth.cycles) >= cycles)
        if cell.state == "FAULT":
            # the fault's queued stop reaches the line, the line coasts down and the block comes to rest
            cell.settle()
    finally:
        cell.eyes.close()
    if cell.state == "FAULT":
        st = c["s"]["stop"]
        print(f"validate: after the fault the line at {cell.line.speed:g} mm/s; the block at rest at "
              f"{V.station(r, V.truth(r)):.2f} mm (zone {st['zone_from_mm']:.2f} to {st['zone_to_mm']:.2f}), "
              f"{float(np.linalg.norm(r['data'].qvel[truth.dof:truth.dof + 3])) * 1000.0:.4f} mm/s, "
              f"{'on' if truth.on else 'OFF'} the chain", flush=True)
    ok = len(truth.cycles) == cycles and all(truth.cycles)
    print(f"validate: {'PASS' if ok else 'FAIL'}: {sum(truth.cycles)} of {cycles} cycles pass"
          + (f", {cycles - len(truth.cycles)} not run after the fault" if len(truth.cycles) < cycles else "")
          + f"; {cell.now():.1f} s of sim in {time.perf_counter() - t0:.0f} s wall")
    return 0 if ok else 1


def checks(c) -> list:
    t0 = time.perf_counter()
    kit = V.tools(c)
    twin = kit[0]
    cfg, st, bc = c["cfg"], c["s"]["stop"], c["cfg"]["block"]
    v = cfg["line"]["speed_mm_s"]
    u = c["u"]
    place = S.locate(u, S.place_point(u, c["s"]))[0]
    near = V.trigger(c) + v * V.LEAD_S + st["coast_mm"]
    out = []
    seen = {}

    def score(cell, moment):
        if moment in ("PICK", "VERIFY"):
            seen[moment] = V.truth(cell.r)

    def again(cell):
        return cell.log[-1][1:] == ("VERIFY", "RUN")

    run = trial(c, kit, place, V.SEED, poke=score, until=again)
    cell = run["cell"]
    path = [cell.log[0][1]] + [e[2] for e in cell.log]
    times = [("RUN", cell.log[0][0])] + [(e[2], b[0] - e[0]) for e, b in zip(cell.log, cell.log[1:])]
    ok = path == [*ACTIVE, "RUN"]
    rest = V.station(c, seen["PICK"]) if "PICK" in seen else math.nan
    put = float(np.linalg.norm(seen["VERIFY"][:2, 3] - run["eyes"].place[:2])) if "VERIFY" in seen else math.nan
    out.append((f"cell: one cycle from the place point ({place:.0f} mm) round the U, {' -> '.join(path)}"
                + (f" ({cell.why})" if cell.why else "") + "; sim time in each: "
                + ", ".join(f"{n} {s:.2f} s" for n, s in times) + f"; the block came to rest at {rest:.2f} mm (zone "
                f"{st['zone_from_mm']:.2f} to {st['zone_to_mm']:.2f}) and was set down {put:.2f} mm off the place "
                f"point; {run['sim_s']:.1f} s of sim in {run['wall_s']:.1f} s wall, {run['sim_s'] / run['wall_s']:.2f} "
                f"to 1, the occlusion passes skipped", ok and st["zone_from_mm"] <= rest <= st["zone_to_mm"]))

    def blinded(cell, moment):
        if moment == "STOP":
            cell.eyes.when = cell.now()

    mid = (place - st["pick_mm"]) / (2 * v)
    for what, at, when, poke in (("as the ride starts", place, 0.0, None),
                                 ("on the idler leg", place, V.LEAD_S, None),
                                 ("mid-U", place, mid, None),
                                 ("on the drive leg", near, V.LEAD_S / 2, None),
                                 ("as the stop is told", near, math.inf, blinded)):
        x = trial(c, kit, at, V.SEED + 1, eyes=lambda r, w=when: Blind(r, w), poke=poke)
        hit = x["eyes"].hit
        where = (f"the block truly at {hit['station']:.0f} mm, where the overhead "
                 f"{'would have seen it' if hit['would'] else 'could not see it'}" if hit else "never")
        out.append((f"cell: the overhead blinded {what} ({where}): {x['cell'].state} ({x['cell'].why}); the line "
                    f"{'stopped' if x['speed'] == 0.0 else 'STILL RUNNING'} with the block {x['margin']:.1f} mm short "
                    f"of the end of the U", x["cell"].state == "FAULT" and x["speed"] == 0.0 and x["margin"] > 0))
    x = trial(c, kit, near, V.SEED + 2, line=Jammed)
    jammed, at = x["cell"], next((t for t, _, s in x["cell"].log if s == "FAULT"), math.inf)
    out.append((f"cell: the chain jammed as the line starts: {jammed.state} ({jammed.why}) at {at:.3f} s, its deadline "
                f"{jammed.due:.3f} s", jammed.state == "FAULT" and (jammed.why or "").startswith("RUN")
                and "deadline" in jammed.why and at <= jammed.due + c["model"].opt.timestep))
    from cad.ke50.u_cell import read_inputs, stop_zone

    # each number the line runs by given bad entries in turn, in memory, through the study's own stop zone: each is
    # refused by name; the layout's own values load
    inp = read_inputs({"cell": cfg}, u)
    walk = [("speed_mm_s", 0.0), ("speed_mm_s", -v), ("speed_mm_s", math.nextafter(inp["top_mm_s"], math.inf)),
            ("ramp_mm_s2", -200.0), ("ramp_mm_s2", 0.0), ("detect_fps", 0.0), ("detect_fps", math.inf),
            ("capture_frames", 0), ("capture_frames", 1.5), ("missed_frames", -1), ("missed_frames", 0.5),
            ("missed_frames", True), ("face_clear_mm", -1.0), ("face_clear_mm", math.nan)]
    tries = [(f"the line's {k}", {**cfg, "line": {**cfg["line"], k: x}}, inp) for k, x in walk]
    tries.append(("the line camera's frame rate", cfg, {**inp, "camera_fps": 0.0}))
    tries += [(f"camera {n}'s detect_fps", {**cfg, "cameras": {**cfg["cameras"], n: {**x, "detect_fps": 0.0}}}, inp)
              for n, x in cfg["cameras"].items() if isinstance(x, dict) and "detect_fps" in x]
    refused = []
    for name, bad, i in tries:
        try:
            stop_zone(bad, i, u)
        except SystemExit as e:
            refused += [name] if name in str(e) else []
    own = stop_zone(cfg, inp, u)
    out.append((f"layout: each number the line runs by, given a bad entry, is refused by name as the layout loads: "
                f"{len(refused)} of {len(tries)} ({len(walk)} line entries, the line camera's frame rate, "
                f"{len(tries) - len(walk) - 1} cameras' detection rates); its own values load, a coast of "
                f"{own['coast_mm']:.1f} mm", len(refused) == len(tries) and own["coast_mm"] > 0.0))
    x = trial(c, kit, near, V.SEED + 2, line=Deaf)
    out.append((f"cell: the line's first stop lost: {x['cell'].state} ({x['cell'].why}); the block came to rest "
                f"{x['margin']:.1f} mm short of the end of the U",
                x["cell"].state == "FAULT" and "past the zone" in (x["cell"].why or "") and x["margin"] > 0))

    def taken(cell, moment):
        if moment == "grasp":
            S.put(cell.r, place - V.LEAD_S * v)

    def stuck(cell, moment):
        if moment == "close":
            a = cell.js[6][1]
            jam["range"] = (c["model"].actuator_ctrlrange[a].copy(), int(c["model"].actuator_ctrllimited[a]))
            c["model"].actuator_ctrlrange[a] = cell.data.qpos[cell.js[6][0]]
            c["model"].actuator_ctrllimited[a] = 1

    def under(cell, moment):
        from sim.twin import WRIST_BODY

        if moment == "grasp":
            blk = V.truth(cell.r)
            blk[:2, 3] = cell.data.geom_xpos[c["model"].geom(f"pad_{WRIST_BODY}").id][:2] * 1000.0
            S.stage(cell.r, twin, {}, blk)

    def knocked(cell, moment):
        if moment == "lower":
            S.put(cell.r, place + V.OUT * bc["place_mm"])

    jam = {}
    for what, poke, state, want in (
            ("the block taken away as the jaws come down", taken, "PICK", "does not hold"),
            ("the jaw's servo stuck open as it is told to close", stuck, "PICK", "does not hold"),
            ("the block moved under the fixed jaw as it comes down", under, "PICK", "did not settle at grasp height"),
            (f"the block knocked {V.OUT * bc['place_mm']:g} mm along the chain after the place", knocked, "VERIFY",
             "outside tolerance")):
        try:
            x = trial(c, kit, near, V.SEED + 3, poke=poke)
        finally:
            if jam:
                a = A.joints(c)[6][1]
                c["model"].actuator_ctrlrange[a], c["model"].actuator_ctrllimited[a] = jam.pop("range")
        why = x["cell"].why or ""
        out.append((f"cell: {what}: {x['cell'].state} ({why})",
                    x["cell"].state == "FAULT" and why.startswith(state) and want in why))
    print(f"the cell's checks took {time.perf_counter() - t0:.0f} s")
    return out
