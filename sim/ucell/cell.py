import math
import sys
import time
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
        self.js = A.joints(r)
        self.watched, self.pending, self.orders = set(), [], []
        self.log, self.why, self.rest, self.target, self.plan = [], None, None, None, None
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

    def look(self, name, decide) -> dict:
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
        # line as the stop would have.
        d = self.look("bench", lambda f: V.track(self.eyes, f))
        if not d["seen"]:
            return self.fault(f"the overhead does not see the block to start the line ({1 + self.missed} frames)")
        if (out := self.past(d)) is not None:
            return out
        newest = d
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
                return "stop", f"the block {s['ahead']:.1f} mm from the drive end by its sighting {age:.2f} s ago"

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
        a = self.look("wrist", lambda f: V.align(self.eyes, f, self.measured()))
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
        if (out := self.moves(["lift"], q, {})) is not None:
            return out
        d = self.look("low", lambda f: V.grasped(self.eyes, f, self.measured(), self.target))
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
        d = self.look("bench", lambda f: V.placed(self.eyes, f))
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
    return {"cell": cell, "r": r, "eyes": e, "station": st, "margin": st - c["cfg"]["block_mm"] / 2,
            "sim_s": cell.now(), "wall_s": time.perf_counter() - t0, "speed": cell.line.speed}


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
