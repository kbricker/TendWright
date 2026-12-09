"""Where do the joints go to put the tool THERE? (plan #606)

Every motion in this repo until now has been authored in joint space —
ticks or degrees, per joint, chosen by a human looking at the arm or the
viewer. That is fine while a person picks the poses. It stops working
the moment a camera does, because an object appears at a Cartesian
position nobody chose in advance, and "move the gripper to (x, y, z)"
was not expressible anywhere in the codebase.

NO NEW DEPENDENCY. `mink` (MuJoCo differential IK) has been in
pyproject.toml since the early ladder planning and was never used; its QP
solver `daqp` came with it. So this module is wiring, not adoption.

WHAT IT ADDS ON TOP OF mink, and why each part is load-bearing:

**Ticks, not qpos.** mink solves in model coordinates. The arm speaks
servo ticks. `Twin.tick_of` bridges them, and the round trip quantises
to 0.088 deg — small, but it means the pose that gets COMMANDED is not
exactly the pose that was SOLVED, so the residual is re-measured after
the conversion rather than taken from the solver.

**Reachability, which the solver does not report.** Ask mink for a point
outside the workspace and it does not fail: it converges to the nearest
point it can reach and stops, quietly. Measured on this arm, that is a
stable non-zero residual (~7.6 mm for a target just outside; the arm
simply stretches toward it). Since vision will hand us positions nobody
vetted, the residual IS the reachability test, and this module refuses
above a threshold instead of returning a confident wrong answer.

**Joint limits that are the ARM's, not the model's.** These differ in
both directions — #670 recorded the calibrated range exceeding the
model's on j2 and j6, and the reverse holds on j3, where the model
permits elbow angles the real arm cannot reach. Constrained by the
model, mink solved happily into that surplus and the tick conversion
clamped it back: solver residual 0.000 mm, actual residual 26 mm,
reported as a success. That bug is why the constraint lives on a private
narrowed model here. "We have the library" was never the same as "we
have IK".

Unregularised solving is also simply worse: on an unreachable target it
settles 722 mm away where this module settles 288 mm, i.e. it fails to
even stretch toward the point.

WHICH WAY IS +Y. Targets are in the RIG frame (`sim/rig.py`): +X is the
direction the arm reaches, +Z is up, and it is right-handed, so **+Y is
the arm's LEFT**. This module is where a lateral coordinate first
acquires meaning — the collision gate never needed one — and it is
therefore the first thing a mirrored joint breaks. It was mirrored:
until 2026-07-30 the twin's j1 mapping put positive pan to the arm's
right, so a solve for a target on the left returned a pose that reaches
right, with a residual of ~0 and a confident SUCCESS. The residual is
computed in the same frame as the target, so it cannot catch a mirror —
no reachability check can. Plan 714.6; `sim.twin selftest` pins the sign
now.

WHAT THIS DOES NOT DO. It answers "can the arm reach there", not "can it
get there safely" — the path is not checked here. `hardware.bench.
posegate` answers that, and the two are complementary: IK finds a pose,
the gate decides whether the arm may travel to it.

ORIENTATION IS OPT-IN. A plain solve is position only, so the tool's
approach angle is whatever the solver lands on. `plumb_yaw_deg` asks
for a grasp instead (plan 1480): the grip point (the `gripperframe`
site, not the tool body) on the target, the gripper pointing straight
down, and the jaws closing toward that yaw. j5 travels less than half a
turn, so of two opposite yaws at most one is ever graspable; the
selftest prints how much.

    uv run python -m sim.ik 250 -40 120       # a target in rig mm
    uv run python -m sim.ik selftest
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field

import numpy as np

# Solver settings, all measured rather than picked. See the selftest,
# which fails if any of them stops holding.
SOLVER = "daqp"          # ships with mink; quadprog/osqp/scs are not installed
ITERATIONS = 300         # 0.0001 mm on reachable targets; 100 gets ~0.01 mm
DT = 0.01
DAMPING = 1e-2
POSTURE_COST = 1e-4      # regulariser only — high enough and it fights the task
LM_DAMPING = 1.0

# Above this, the solver stopped short of the target rather than on it,
# which means the point is outside the workspace (or behind a joint
# limit). Reachable solves land 5 orders of magnitude below this; the
# nearest miss measured was 7.6 mm. Nothing lives in between, so the
# threshold is not delicate.
REACH_TOL_MM = 1.0

# A grasp weights position far above orientation, measured on plumb
# targets (plan 1480). At equal costs a yaw past j5's stop came back
# 80-260 mm off the point with the orientation within a few degrees: it
# read as out of reach when only the yaw was. At 300 the point holds to
# a third of a millimetre and the miss shows as orientation, which is
# the half a caller can change. Reachable targets also converge sooner,
# all by iteration 50 of the 300.
GRASP_POSITION_COST = 300.0      # per metre
GRASP_ORIENTATION_COST = 1.0     # per radian


@dataclass(frozen=True)
class Solution:
    """A solved pose, and an honest account of how well it worked."""

    ticks: dict[int, int]
    residual_mm: float          # AFTER quantisation to ticks
    solver_residual_mm: float   # before it, i.e. what mink achieved
    target_mm: tuple[float, float, float]
    reached_mm: tuple[float, float, float]
    clamped: dict[int, float] = field(default_factory=dict)
    # Set only by a grasp solve (`plumb_yaw_deg`); None otherwise, and then
    # `reachable` is the position check alone, as it always was. Yaws are
    # the way the jaws close, degrees CCW from rig +X.
    yaw_deg: float | None = None
    orient_err_deg: float | None = None         # AFTER quantisation
    solver_orient_err_deg: float | None = None
    orient_tol_deg: float | None = None
    tilt_deg: float | None = None               # gripper off straight down
    reached_yaw_deg: float | None = None

    @property
    def reachable(self) -> bool:
        ok = self.residual_mm <= REACH_TOL_MM
        if self.orient_err_deg is None:
            return ok
        return ok and self.orient_err_deg <= self.orient_tol_deg

    def __str__(self) -> str:
        t, r = self.target_mm, self.reached_mm
        if self.reachable:
            head = "REACHABLE"
        elif not self.residual_mm <= REACH_TOL_MM:
            head = f"OUT OF REACH by {self.residual_mm:.1f} mm"
        else:
            head = f"NO PLUMB GRASP AT YAW {self.yaw_deg:+.1f} deg"
        point = "tool" if self.yaw_deg is None else "grip point"
        lines = [f"{head} — target ({t[0]:.1f}, {t[1]:.1f}, {t[2]:.1f}) mm, "
                 f"{point} lands ({r[0]:.1f}, {r[1]:.1f}, {r[2]:.1f}) mm"]
        if self.reachable:
            lines.append(f"  residual {self.residual_mm:.4f} mm "
                         f"(solver {self.solver_residual_mm:.4f} mm, the rest "
                         f"is rounding to whole ticks)")
        if self.yaw_deg is not None:
            lines.append(
                f"  orientation off by {self.orient_err_deg:.3f} deg (solver "
                f"{self.solver_orient_err_deg:.4f}, tolerance "
                f"{self.orient_tol_deg:.3f}): gripper {self.tilt_deg:.3f} deg "
                f"off straight down, jaws close toward "
                f"{self.reached_yaw_deg:+.2f} deg for {self.yaw_deg:+.2f}")
        for i, t_ in sorted(self.ticks.items()):
            lines.append(f"  j{i} = {t_}")
        for i, deg in sorted(self.clamped.items()):
            lines.append(f"  note: joint {i} clamped {deg:.2f} deg to the "
                         f"model's range")
        return "\n".join(lines)


class Solver:
    """Cartesian target -> servo ticks, in the rig frame.

    The frame is `sim.rig`'s: millimetres, origin at the m1 rotation
    centre, +Z up. Deliberately the same one `rig spec` and `rig where`
    already print, so a number read off one tool can be handed to this
    one without a conversion nobody wrote down.
    """

    def __init__(self, twin=None):
        import mujoco

        from sim.rig import Rig
        from sim.twin import TOOL_BODY, Twin

        self.twin = twin or Twin()
        self.rig = Rig(self.twin)
        self.model = self.twin.model
        self.tool = TOOL_BODY
        self._mujoco = mujoco
        self._data = mujoco.MjData(self.model)

        # THE SOLVER GETS THE ARM'S LIMITS, NOT THE MODEL'S.
        #
        # These are not the same set, and not in a single direction:
        # #670 recorded the calibrated range exceeding the model's on j2
        # and j6, and the reverse holds on j3 — the model permits elbow
        # angles the real arm cannot reach. Left alone, mink solves
        # happily into that surplus, and converting the result to ticks
        # clamps it back, silently moving the tool. Measured before this
        # was fixed: solver residual 0.000 mm, actual residual 26 mm,
        # reported as a success. A confident wrong answer is the one
        # failure this module exists to prevent, so the constraint moves
        # to where it can prevent it rather than where it is convenient.
        #
        # A private model copy because `twin.model` is shared and the
        # gate must keep judging the arm's real range, not this narrowed
        # one — narrowing THAT would make the gate unconservative.
        from sim.twin import MODEL_XML
        self._ik_model = mujoco.MjModel.from_xml_path(str(MODEL_XML))
        for i, cal in self.twin.cals.items():
            adr = self.twin._adr[i]
            jid = int(np.argmax(self.model.jnt_qposadr == adr))
            # qpos_of already clamps to the model range, so taking the
            # calibrated ends through it yields the INTERSECTION of the
            # two ranges — the poses that are both modellable and
            # physically achievable.
            ends = sorted(self.twin.qpos_of(i, t)[0]
                          for t in (cal.min, cal.max))
            self._ik_model.jnt_range[jid] = ends
            self._ik_model.jnt_limited[jid] = 1
        # Derived on the first grasp solve, so a position-only Solver does
        # exactly the work it always did.
        self._grasp = None

    # THE GRASP FRAME, every part of it read off the model on first use.
    #
    # The point is the `gripperframe` site, the one `sim.reach` measures
    # the plumb annulus at, so the zone and the IK name the same point. It
    # rides the roll link, so opening the jaws does not move it, and it sits
    # on the FIXED jaw's inner face at the closed tip: the moving jaw closes
    # onto it. A part of width w gripped square therefore has its centre w/2
    # from the site, against the closing direction, and that offset is the
    # caller's to add.
    #
    # Approach: the gripper points from its roll joint (j5) toward the site.
    # Closing: how the moving jaw's material at the site moves as j6 runs
    # from the frame's open tick to its closed one. Both are fixed in the
    # site's frame, so they are taken once, at rest.
    #
    # The orientation tolerance is REACH_TOL_MM carried to the far end of
    # the gripper: the turn about the grip point that moves the roll joint,
    # one gripper length away, by that much. Past it, some part of the
    # gripper sits further from the asked pose than the position check
    # allows at the tip. The selftest prints it beside the floor that tick
    # rounding sets.
    def _grasp_frame(self):
        if self._grasp is not None:
            return self._grasp
        from hardware.errors import BenchError
        from hardware.units import PctFrame
        from sim.reach import GRIP_SITE

        mujoco, m, d = self._mujoco, self.model, self._data
        site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, GRIP_SITE)
        if site < 0:
            raise BenchError(
                f"the model has no `{GRIP_SITE}` site, so a grasp has no grip "
                f"point", "the vendored model changed; see sim.reach")
        jaw = self.twin.cals[6]
        if not isinstance(jaw.frame, PctFrame):
            raise BenchError(
                "j6 has no open/closed frame, so which way the jaws close is "
                "unknown", "ratify j6's pct_open frame in calibration.json")
        d.qpos[:] = self.twin._rest_qpos
        mujoco.mj_forward(m, d)
        p = d.site_xpos[site].copy()
        R = d.site_xmat[site].reshape(3, 3).copy()
        roll, grip = self.twin._jid[5], self.twin._jid[6]
        arm = p - d.xanchor[roll]
        approach = d.xaxis[roll] * np.sign(d.xaxis[roll] @ arm)
        shut = (self.twin.qpos_of(6, jaw.frame.closed_tick)[0]
                - self.twin.qpos_of(6, jaw.frame.open_tick)[0])
        close = np.sign(shut) * np.cross(d.xaxis[grip], p - d.xanchor[grip])
        close = close - (close @ approach) * approach
        a, c = R.T @ approach, R.T @ (close / np.linalg.norm(close))
        length_mm = float(np.linalg.norm(arm)) * 1000.0
        tol = math.degrees(2.0 * math.asin(REACH_TOL_MM / (2.0 * length_mm)))
        self._grasp = (site, np.column_stack([a, c, np.cross(a, c)]), tol,
                       length_mm)
        return self._grasp

    @property
    def orient_tol_deg(self) -> float:
        return self._grasp_frame()[2]

    def _plumb_goal(self, yaw_deg: float) -> np.ndarray:
        y = math.radians(yaw_deg)
        down = np.array([0.0, 0.0, -1.0])
        close = np.array([math.cos(y), math.sin(y), 0.0])
        world = np.column_stack([down, close, np.cross(down, close)])
        return world @ self._grasp_frame()[1].T

    def grip_at(self, ticks: dict[int, int]):
        return self._grip(self._qpos_for(ticks))

    def _grip(self, qpos: np.ndarray):
        site = self._grasp_frame()[0]
        self._data.qpos[:] = qpos
        self._mujoco.mj_forward(self.model, self._data)
        p = (self._data.site_xpos[site] - self.rig._origin) * 1000.0
        return (tuple(float(v) for v in p),
                self._data.site_xmat[site].reshape(3, 3).copy())

    # (orientation error, tilt off straight down, yaw the jaws close
    # toward), degrees. The error is the whole turn between the two
    # frames, taken by atan2 so it stays exact near zero, where acos of a
    # trace loses about half its digits.
    def _orientation(self, R: np.ndarray, goal: np.ndarray):
        e = goal.T @ R
        s = 0.5 * math.hypot(e[2, 1] - e[1, 2], e[0, 2] - e[2, 0],
                             e[1, 0] - e[0, 1])
        err = math.degrees(math.atan2(s, 0.5 * (np.trace(e) - 1.0)))
        axes = self._grasp_frame()[1]
        a, c = R @ axes[:, 0], R @ axes[:, 1]
        tilt = math.degrees(math.atan2(math.hypot(a[0], a[1]), -a[2]))
        return err, tilt, math.degrees(math.atan2(c[1], c[0]))

    def tool_at(self, ticks: dict[int, int]) -> tuple[float, float, float]:
        """Where the tool actually ends up for a pose in ticks — forward
        kinematics, used to grade the solver rather than trust it."""
        return self.rig.tool_point(self._qpos_for(ticks))

    def _qpos_for(self, ticks: dict[int, int]) -> np.ndarray:
        qpos = self.twin._rest_qpos.copy()
        for i, tick in ticks.items():
            q, _ = self.twin.qpos_of(i, tick)
            qpos[self.twin._adr[i]] = q
        return qpos

    def solve(self, target_mm, seed_ticks: dict[int, int] | None = None,
              iterations: int = ITERATIONS,
              plumb_yaw_deg: float | None = None) -> Solution:
        """Find ticks putting the tool at `target_mm` in the rig frame —
        or, given `plumb_yaw_deg`, the grip point, plumb, jaws closing
        toward that yaw.

        `seed_ticks` is where the search starts. IK is local, so the seed
        decides WHICH solution you get on an arm with more than one — for
        an incremental move pass the arm's current pose, and the result
        stays near it instead of flipping the elbow to an equally valid
        but wildly different configuration.
        """
        import mink

        target = np.asarray(target_mm, dtype=float)
        seed = dict(seed_ticks) if seed_ticks else {
            i: c.rest for i, c in self.twin.cals.items()}
        q_seed = self._qpos_for(seed)

        # The rig frame is millimetres offset from m1; mink works in the
        # model's metres. Convert here, once, rather than at each caller.
        world = self.rig._origin + target / 1000.0

        # With `plumb_yaw_deg` the target is the GRIP POINT, gripper
        # straight down, jaws closing toward that yaw (see _grasp_frame).
        # Without it, exactly the position-only task this always solved.
        if plumb_yaw_deg is None:
            goal = None
            task = mink.FrameTask(frame_name=self.tool, frame_type="body",
                                  position_cost=1.0, orientation_cost=0.0,
                                  lm_damping=LM_DAMPING)
            task.set_target(mink.SE3.from_rotation_and_translation(
                mink.SO3.identity(), world))
        else:
            from sim.reach import GRIP_SITE

            goal = self._plumb_goal(plumb_yaw_deg)
            task = mink.FrameTask(frame_name=GRIP_SITE, frame_type="site",
                                  position_cost=GRASP_POSITION_COST,
                                  orientation_cost=GRASP_ORIENTATION_COST,
                                  lm_damping=LM_DAMPING)
            task.set_target(mink.SE3.from_rotation_and_translation(
                mink.SO3.from_matrix(goal), world))
        posture = mink.PostureTask(self._ik_model, cost=POSTURE_COST)
        posture.set_target(q_seed)

        cfg = mink.Configuration(self._ik_model)
        cfg.update(q_seed.copy())
        limits = [mink.ConfigurationLimit(self._ik_model)]
        for _ in range(iterations):
            v = mink.solve_ik(cfg, [task, posture], DT, solver=SOLVER,
                              damping=DAMPING, limits=limits)
            cfg.integrate_inplace(v, DT)

        # Grade the SOLVER's own answer...
        self._data.qpos[:] = cfg.q
        self._mujoco.mj_forward(self.model, self._data)
        if goal is None:
            solver_reached = self.rig.tool_point(cfg.q)
        else:
            solver_reached, frame = self._grip(cfg.q)
            solver_orient = self._orientation(frame, goal)[0]
        solver_res = float(np.linalg.norm(np.asarray(solver_reached) - target))

        # ...then again after quantising to whole ticks, because that is
        # the pose the arm will actually be commanded to. Reporting the
        # solver's residual alone would flatter the result. The same goes
        # for orientation: rounding j2-j4 tilts the gripper and rounding
        # j1/j5 turns the jaws, so that too is measured on the ticks.
        ticks, clamped = {}, {}
        for i in sorted(self.twin.cals):
            q = float(cfg.q[self.twin._adr[i]])
            tick = self.twin.tick_of(i, q)
            cal = self.twin.cals[i]
            lo, hi = min(cal.min, cal.max), max(cal.min, cal.max)
            bounded = max(lo, min(hi, tick))
            if bounded != tick:
                clamped[i] = abs(tick - bounded) * 360.0 / 4096.0
            ticks[i] = bounded
        if goal is None:
            reached = self.tool_at(ticks)
            res = float(np.linalg.norm(np.asarray(reached) - target))
            return Solution(ticks, res, solver_res, tuple(target),
                            tuple(reached), clamped)
        reached, frame = self.grip_at(ticks)
        res = float(np.linalg.norm(np.asarray(reached) - target))
        err, tilt, yaw = self._orientation(frame, goal)
        return Solution(ticks, res, solver_res, tuple(target),
                        tuple(reached), clamped,
                        yaw_deg=float(plumb_yaw_deg), orient_err_deg=err,
                        solver_orient_err_deg=solver_orient,
                        orient_tol_deg=self.orient_tol_deg, tilt_deg=tilt,
                        reached_yaw_deg=yaw)


def solve(target_mm, seed_ticks=None, plumb_yaw_deg=None) -> Solution:
    """One-shot convenience — builds a Solver each call, so prefer the
    class when solving repeatedly (model load dominates)."""
    return Solver().solve(target_mm, seed_ticks, plumb_yaw_deg=plumb_yaw_deg)


# --------------------------------------------------------------------


def cmd_solve(args: list[str]) -> int:
    try:
        target = [float(a) for a in args]
    except ValueError:
        print("targets are three numbers: x y z, in rig mm")
        return 2
    if len(target) != 3:
        print("need exactly three numbers: x y z, in rig mm")
        return 2
    s = Solver()
    sol = s.solve(target)
    print(sol)
    if not sol.reachable:
        return 1
    # The gate is a separate question and worth answering in the same
    # breath, because "reachable" reads as "fine" otherwise.
    try:
        from hardware.bench.posegate import PoseGate
        gate = PoseGate(sorted(s.twin.cals))
        rest = {i: c.rest for i, c in s.twin.cals.items()}
        v = gate.check_sequence([rest, sol.ticks], label="ik-target")
        print(f"\nfrom rest, the gate says: {v.detail}")
    except Exception as exc:
        print(f"\n(gate not consulted: {exc})")
    return 0


def selftest() -> int:
    fails = []

    def check(name, cond, detail=""):
        print(f"  {'ok  ' if cond else 'FAIL'} {name}"
              f"{'  ' + detail if detail else ''}")
        if not cond:
            fails.append(name)

    from sim.twin import Twin

    twin = Twin()
    s = Solver(twin)
    rest = {i: c.rest for i, c in twin.cals.items()}

    print("tick <-> qpos round-trip (the bridge IK depends on)")
    # Only ticks the MODEL can actually represent round-trip. qpos_of
    # clamps, and on j2/j6 the calibrated range runs past the model's
    # (#670), so the range ends deliberately do NOT come back — an
    # earlier version of this test used them and read 233 ticks of
    # "error" that was the documented clamp doing its job.
    worst, clamped_seen = 0.0, 0
    for i, cal in sorted(twin.cals.items()):
        lo, hi = min(cal.min, cal.max), max(cal.min, cal.max)
        for tick in (cal.rest, (lo + hi) // 2, lo + (hi - lo) // 4,
                     hi - (hi - lo) // 4, lo, hi):
            q, clamp = twin.qpos_of(i, tick)
            if clamp > 1e-9:
                clamped_seen += 1
                continue
            worst = max(worst, abs(twin.tick_of(i, q) - tick))
    check("unclamped ticks round-trip to within a tick", worst <= 1,
          f"worst {worst:.0f} tick(s)")
    check("...and the clamped ends were skipped, not silently passed",
          clamped_seen > 0, f"{clamped_seen} tick(s) sat outside the model "
                            f"range — the #670 clamp, working as documented")

    print("\nreachable targets — FK out, IK back")
    rng = np.random.default_rng(11)
    errs = []
    for trial in range(6):
        pose = {i: int(rng.uniform(min(c.min, c.max) + 200,
                                   max(c.min, c.max) - 200))
                for i, c in twin.cals.items()}
        target = s.tool_at(pose)           # reachable BY CONSTRUCTION
        sol = s.solve(target)
        errs.append(sol.residual_mm)
        check(f"trial {trial} recovers a real pose", sol.reachable,
              f"residual {sol.residual_mm:.4f} mm")
    # The floor here is NOT the solver — it is the servo. One tick is
    # 0.088 deg, which at this arm's reach is a few tenths of a
    # millimetre at the tool, so no amount of solving gets below it.
    # Worth knowing before anyone expects to grasp to a tighter
    # tolerance than the encoder can express.
    check("reachable solves land at the tick-quantisation floor",
          max(errs) < 0.5, f"worst {max(errs):.4f} mm — the solver itself "
                           f"gets to ~0.0002 mm; the rest is rounding to "
                           f"whole ticks, and is a hardware floor")
    check("...which is far below the reachability threshold",
          max(errs) < REACH_TOL_MM / 2,
          f"{max(errs):.4f} mm vs tol {REACH_TOL_MM} mm")
    check("no reachable solve needed clamping",
          all(not s.solve(s.tool_at({i: c.rest for i, c in twin.cals.items()}
                                    )).clamped for _ in [0]),
          "a clamp here means the solver proposed a pose the arm cannot "
          "reach — the 26 mm bug")

    print("\nunreachable targets must be REFUSED, not answered confidently")
    # Straight up beyond full extension, and far out sideways. Both are
    # outside the workspace by a wide margin.
    for name, target in (("2 m overhead", (0.0, 0.0, 2000.0)),
                         ("1.5 m sideways", (1500.0, 0.0, 100.0)),
                         ("below the table", (200.0, 0.0, -500.0))):
        sol = s.solve(target)
        check(f"{name} is flagged out of reach", not sol.reachable,
              f"residual {sol.residual_mm:.1f} mm")

    print("\nthe seed decides which solution you get")
    target = s.tool_at({**rest, 2: rest[2] + 600, 3: rest[3] - 600})
    near = s.solve(target, seed_ticks=rest)
    far = s.solve(target, seed_ticks={i: (min(c.min, c.max)
                                          + max(c.min, c.max)) // 2
                                      for i, c in twin.cals.items()})
    check("both seeds reach the same point", near.reachable and far.reachable,
          f"{near.residual_mm:.4f} / {far.residual_mm:.4f} mm")
    spread = max(abs(near.ticks[i] - far.ticks[i]) for i in near.ticks)
    print(f"       (they differ by up to {spread} ticks in joint space — "
          f"same tool position, different arm configuration)")

    print("\nthe solver is held to the ARM's limits, not the model's")
    # This is the 26 mm bug, pinned. Solving against the MODEL's limits
    # lets j3 past the arm's calibrated range; converting to ticks then
    # clamps it back and moves the tool, while the solver reports a
    # perfect fit. The check is that the shipped path never produces a
    # tick outside the calibrated range, and that the naive path does —
    # so this cannot pass by the difference having quietly evaporated.
    import mink
    target = s.tool_at({**rest, 2: rest[2] + 400})
    sol = s.solve(target)
    out = {i: t for i, t in sol.ticks.items()
           if not (min(twin.cals[i].min, twin.cals[i].max) <= t
                   <= max(twin.cals[i].min, twin.cals[i].max))}
    check("every solved tick is inside the arm's calibrated range", not out,
          str(out))
    check("...and nothing had to be clamped", not sol.clamped,
          str(sol.clamped))

    world = s.rig._origin + np.asarray(target) / 1000.0
    task = mink.FrameTask(frame_name=s.tool, frame_type="body",
                          position_cost=1.0, orientation_cost=0.0,
                          lm_damping=LM_DAMPING)
    task.set_target(mink.SE3.from_rotation_and_translation(
        mink.SO3.identity(), world))
    posture = mink.PostureTask(s.model, cost=POSTURE_COST)
    posture.set_target(s._qpos_for(rest))
    cfg = mink.Configuration(s.model)                    # the WIDE model
    cfg.update(s._qpos_for(rest).copy())
    for _ in range(ITERATIONS):
        cfg.integrate_inplace(
            mink.solve_ik(cfg, [task, posture], DT, solver=SOLVER,
                          damping=DAMPING,
                          limits=[mink.ConfigurationLimit(s.model)]), DT)
    naive_out = {}
    for i in sorted(twin.cals):
        tick = twin.tick_of(i, float(cfg.q[twin._adr[i]]))
        lo, hi = min(twin.cals[i].min, twin.cals[i].max), \
            max(twin.cals[i].min, twin.cals[i].max)
        if not lo <= tick <= hi:
            naive_out[i] = tick
    check("model-limited solving DOES leave the arm's range (the bug)",
          bool(naive_out), f"joints {naive_out} — outside the calibrated "
                           f"range, which is what used to get clamped")

    print("\nposition-only solves are untouched by the grasp option")
    # Recorded before plan 1480 added `plumb_yaw_deg`, on that day's
    # calibration. A re-calibration moves these legitimately: re-record
    # them then, and never to make a code change pass.
    mid = {i: (min(c.min, c.max) + max(c.min, c.max)) // 2
           for i, c in twin.cals.items()}
    golden = (
        ((250.0, -40.0, 120.0), None,
         {1: 2084, 2: 1809, 3: 2453, 4: 2304, 5: 2378, 6: 961}),
        ((200.0, 0.0, 50.0), None,
         {1: 1969, 2: 1669, 3: 2806, 4: 2310, 5: 2338, 6: 961}),
        ((150.0, 120.0, 80.0), None,
         {1: 1522, 2: 1514, 3: 2788, 4: 2431, 5: 2302, 6: 1158}),
        ((180.0, -150.0, 30.0), None,
         {1: 2425, 2: 1940, 3: 2627, 4: 2241, 5: 2321, 6: 961}),
        ((300.0, 50.0, 200.0), None,
         {1: 1891, 2: 2100, 3: 1904, 4: 2269, 5: 2534, 6: 961}),
        ((100.0, -60.0, 250.0), None,
         {1: 2268, 2: 1174, 3: 2419, 4: 2583, 5: 2218, 6: 1047}),
        ((220.0, 90.0, -20.0), mid,
         {1: 1721, 2: 2167, 3: 2554, 4: 2207, 5: 2327, 6: 1674}),
        ((1500.0, 0.0, 100.0), None,
         {1: 1988, 2: 2778, 3: 1292, 4: 2766, 5: 3060, 6: 961}))
    moved = {}
    for target, seed, want in golden:
        got = s.solve(target, seed_ticks=seed).ticks
        if got != want:
            moved[target] = got
    check(f"all {len(golden)} recorded targets solve to the same ticks",
          not moved, str(moved) if moved else "")

    print("\nplumb grasps — grip point on target, gripper straight down, "
          "jaws closing toward a yaw")
    # Reachable BY CONSTRUCTION, like the FK-out/IK-back trials. Each pose
    # keeps the crane relation (j4 = 180 - j2 - j3 in frame degrees, as
    # sim.reach builds its plumb annulus), so a plumb gripper reaches its
    # grip point, and j5 at three places along its travel gives three yaws
    # the jaws can close toward there. The target is then nudged off the
    # pose and each yaw rounded to a whole degree, so the solver has to
    # find a pose rather than recover one, and tick rounding has something
    # to round. The poses keep j4 well inside its travel: at the edge of the
    # plumb workspace the solver gives up orientation before position, by
    # design, and measured (20, 60, 30) at yaw -176 pinned j4 and landed
    # 0.53 deg off, a pass on the tolerance rather than the rounding floor.
    #
    # Graded twice, the second time by things the solve never reads: the
    # frame angles must still sum to 180 (plumb by calibration, not by the
    # site frame), and the moving jaw's centre of mass, driven from j6's
    # open tick to its closed one, must travel along the asked yaw (the
    # closing direction by motion, not by derived axes).
    from sim.twin import TOOL_BODY

    cals, tol = twin.cals, s.orient_tol_deg
    jaw = s._mujoco.mj_name2id(s.model, s._mujoco.mjtObj.mjOBJ_BODY,
                               TOOL_BODY)

    def at_frame(degs):
        return {**rest, **{j: cals[j].frame.tick(d) for j, d in degs.items()}}

    def closes_toward(ticks):
        ends = []
        for t6 in (cals[6].frame.open_tick, cals[6].frame.closed_tick):
            s._data.qpos[:] = s._qpos_for({**ticks, 6: t6})
            s._mujoco.mj_forward(s.model, s._data)
            ends.append(s._data.xipos[jaw].copy())
        v = ends[1] - ends[0]
        return math.degrees(math.atan2(v[1], v[0]))

    lo5, hi5 = sorted((cals[5].min, cals[5].max))
    points, bad, spans = [], [], []
    res, err, crane, closing, unmet = [], [], [], [], []
    for j1, j2, j3 in ((-35.0, 40.0, 50.0), (20.0, 50.0, 55.0),
                       (-20.0, -10.0, 110.0)):
        base = at_frame({1: j1, 2: j2, 3: j3, 4: 180.0 - j2 - j3})
        poses = [{**base, 5: round(lo5 + f * (hi5 - lo5))}
                 for f in (0.1, 0.5, 0.9)]
        bad += [(j1, j2, j3, q[5]) for q in poses
                if not all(min(c.min, c.max) <= q[i] <= max(c.min, c.max)
                           and twin.qpos_of(i, q[i])[1] < 1e-9
                           for i, c in cals.items())]
        yaws = [float(round(closes_toward(q))) for q in poses]
        spans.append(max(yaws) - min(yaws))
        p = tuple(np.asarray(s.grip_at(poses[1])[0]) + (2.5, -1.5, 3.0))
        points.append((p, yaws[1]))
        for yaw in yaws:
            sol = s.solve(p, plumb_yaw_deg=yaw)
            res.append(sol.residual_mm)
            err.append(sol.orient_err_deg)
            crane.append(abs(180.0 - sum(twin.frame_x(i, sol.ticks[i])
                                         for i in (2, 3, 4))))
            closing.append(abs((closes_toward(sol.ticks) - yaw + 180.0)
                               % 360.0 - 180.0))
            if not sol.reachable:
                unmet.append((tuple(round(v, 1) for v in p), yaw))
    check("every built pose is a real one: in range, nothing clamped",
          not bad, str(bad) if bad else f"{len(res)} grasps at "
          f"{len(points)} points, yaws spanning {min(spans):.0f}+ deg each")
    check("each lands AFTER rounding to ticks: point and orientation",
          not unmet, f"worst {max(res):.3f} mm (tol {REACH_TOL_MM:g}), "
                     f"{max(err):.3f} deg (tol {tol:.3f})"
          + (f"; missed {unmet}" if unmet else ""))
    check("...plumb by calibration too: j2+j3+j4 = 180 in frame degrees",
          max(crane) <= tol, f"worst {max(crane):.3f} deg off")
    check("...and the moving jaw closes along the asked yaw",
          max(closing) <= tol, f"worst {max(closing):.3f} deg off, its "
                               f"centre of mass driven open -> closed")
    print(f"       (tolerance {tol:.3f} deg turns the roll joint, "
          f"{s._grasp_frame()[3]:.1f} mm up the gripper, by "
          f"{REACH_TOL_MM:g} mm; tick rounding alone is "
          f"{360.0 / 4096.0:.3f} deg of tilt)")

    print("\nplumb grasps that do not exist are REFUSED")
    p, yaw = points[0]
    sol = s.solve(p, plumb_yaw_deg=yaw + 180.0)
    travel = math.degrees(float(np.ptp(s._ik_model.jnt_range[twin._jid[5]])))
    check("the opposite yaw at a graspable point, on orientation alone",
          not sol.reachable and sol.residual_mm <= REACH_TOL_MM
          and sol.orient_err_deg > tol,
          f"point met to {sol.residual_mm:.3f} mm, jaws {sol.orient_err_deg:.0f}"
          f" deg off: j5 travels {travel:.1f} deg, so about "
          f"{360.0 - travel:.0f} deg of yaws have no grasp at any one point")
    out = at_frame({1: 0.0, 2: 90.0, 3: 0.0, 4: 0.0})
    p = s.grip_at(out)[0]
    sol = s.solve(p, plumb_yaw_deg=math.degrees(math.atan2(p[1], p[0])) + 90.0)
    check("a point the arm reaches outstretched, but not plumb",
          not sol.reachable and sol.orient_err_deg > tol,
          f"best plumb try tilts {sol.tilt_deg:.0f} deg "
          f"({sol.residual_mm:.2f} mm off the point)")
    sol = s.solve((1500.0, 0.0, 100.0), plumb_yaw_deg=90.0)
    check("1.5 m sideways, on position", not sol.reachable
          and sol.residual_mm > REACH_TOL_MM,
          f"residual {sol.residual_mm:.0f} mm")

    print()
    if fails:
        print(f"FAILED: {len(fails)}")
        for f in fails:
            print(f"  - {f}")
        return 1
    print("ik OK")
    return 0


def main() -> int:
    args = sys.argv[1:]
    if not args:
        print("usage: python -m sim.ik X Y Z    (rig mm: origin = m1 "
              "centre, +Z up — the frame `rig spec` prints)")
        print("       python -m sim.ik selftest")
        return 2
    if args[0] == "selftest":
        return selftest()
    return cmd_solve(args)


if __name__ == "__main__":
    raise SystemExit(main())
