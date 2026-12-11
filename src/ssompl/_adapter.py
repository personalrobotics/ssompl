"""OMPL behind ssrobot's planner contract: configuration goals, a geometric path.

OMPL plans in a compound state space with one subspace per joint of the request: a
bounded real line for a joint with position limits, and SO(2) for a continuous joint.
Every state OMPL checks, and every motion between two states, is checked by the same
rule as the bound validator (``OmplValidator``): states at most ``resolution`` apart in
every joint, each one asked of the planning scene. The returned path is then validated
again by that validator, and its report is the result's evidence.
"""

from __future__ import annotations

import itertools
import math
import threading
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from importlib.metadata import version

from ompl import base as ob
from ompl import geometric as og
from ompl import util as ou
from ssrobot import (
    CapabilityError,
    ConfigurationGoal,
    ConstraintClass,
    Diagnostic,
    GeometricPath,
    GoalKind,
    JointKind,
    MotionValidation,
    PlannerCapabilities,
    PlanningRequest,
    PlanningScene,
    PlanResult,
    PlanStatus,
    ResultForm,
    RobotDescription,
    TimedTrajectory,
)
from ssrobot.planning_contracts import (
    InvalidWitness,
    PathInterpolation,
    ValidationFailure,
    ValidationGuarantee,
    ValidationPolicy,
    ValidationSubject,
    ValidatorIdentity,
    constraints_identity,
    goal_identity,
    motion_identity,
    motion_subject,
    path_identity,
    state_identity,
    state_subject,
    trajectory_identity,
    trajectory_subject,
)

TURN = 2 * math.pi

_OMPL = threading.Lock()
"""Held while a plan uses OMPL: from reseeding its process-wide seed generator until the
path is simplified."""

PLANNERS: dict[str, Callable[[ob.SpaceInformation], ob.Planner]] = {
    "RRTConnect": og.RRTConnect,
}
"""The OMPL geometric planners ``OmplOptions.planner`` may name: only the one the committed
conformance report covers."""

SIMPLIFIERS = ("off", "reduce", "full")
"""The values ``OmplOptions.simplify`` may take."""


def _name() -> str:
    return f"ssompl-{version('ssompl')}"


@dataclass(frozen=True, slots=True, kw_only=True)
class OmplOptions:
    """The ``ompl`` backend's options. Every result records them, in an ``ompl.options``
    diagnostic and in its backend."""

    planner: str = "RRTConnect"
    """The OMPL geometric planner, one of ``PLANNERS``."""

    simplify: str = "reduce"
    """How a found path is shortened before it is validated, one of ``SIMPLIFIERS``:
    ``"off"``; ``"reduce"``, OMPL's ``reduceVertices`` then ``collapseCloseVertices``;
    or ``"full"``, OMPL's ``PathSimplifier.simplify``, which shortens more and checks
    several times as many states. If the budget runs out or ``abort`` returns True while
    simplifying, the unsimplified path is returned, never a partly simplified one."""

    resolution: float = 0.01
    """The validator's resolution: the largest change of any joint between checked
    states, in joint units. The conformance kit samples at 0.01 rad."""

    def __post_init__(self) -> None:
        if self.simplify not in SIMPLIFIERS:
            raise ValueError(f"simplify must be one of {list(SIMPLIFIERS)}, not {self.simplify!r}")
        if self.planner not in PLANNERS:
            raise ValueError(f"planner must be one of {sorted(PLANNERS)}, not {self.planner!r}")
        if not (isinstance(self.resolution, float | int) and self.resolution > 0):
            raise ValueError("resolution must be a positive number")
        if not math.isfinite(self.resolution) or isinstance(self.resolution, bool):
            raise ValueError("resolution must be a finite number")

    def describe(self) -> str:
        """The options as one canonical line, as every result records them."""
        return f"planner={self.planner}; simplify={self.simplify}; resolution={self.resolution:g}"


def _wrap(value: float) -> float:
    """``value`` as an angle in [-pi, pi]."""
    return math.remainder(value, TURN)


class OmplValidator:
    """The ``MotionValidator`` an ``OmplPlanner`` applies to one request in one scene:
    states along straight joint-space lines at most ``resolution`` apart in every joint,
    each asked of the scene's ``is_valid``, which checks the position limits and
    disallowed contact at the request's clearance, honoring the scene's allowed
    contacts. Continuous joints are not wrapped: a line moves in raw joint values."""

    def __init__(
        self,
        description: RobotDescription,
        request: PlanningRequest,
        scene: PlanningScene,
        resolution: float,
    ) -> None:
        if not isinstance(request.goal, ConfigurationGoal):
            # It cannot measure the distance to a goal kind the planner does not declare.
            raise CapabilityError("unsupported_goal", "ssompl validates configuration goals only")
        self._scene = scene
        self._request = request
        self._goal = request.goal
        self._resolution = float(resolution)
        self.continuous = tuple(
            description.joint(j).kind is JointKind.CONTINUOUS for j in request.joints
        )
        self._limits = [description.joint(j).limits for j in request.joints]
        self.identity = ValidatorIdentity(
            implementation=_name(),
            policy=ValidationPolicy(
                name="joint_max_subdivision",
                mechanism="joint_subdivision",
                guarantee=ValidationGuarantee.DISCRETE,
                resolution=self._resolution,
                parameters=(("trajectory", "time_step_of_resolution_at_top_speed"),),
                summary=f"Valid at states at most {self._resolution:g} apart in every "
                "joint, each checked by the planning scene; nothing is claimed between "
                "them. A trajectory is checked at times no joint can move further apart "
                "at its effective velocity limit.",
            ),
            snapshot=request.snapshot,
            group=request.group,
            joints=request.joints,
            constraints=constraints_identity(request),
            goal=goal_identity(request),
        )

    def is_valid(self, q: Sequence[float]) -> bool:
        return self._scene.is_valid(q)

    def _failure(self, q: Sequence[float]) -> InvalidWitness | None:
        """Why ``q`` is invalid, without a location, or None if it is valid."""
        if self._scene.is_valid(q):
            return None
        for value, limits in zip(q, self._limits, strict=True):
            if (limits.lower is not None and value < limits.lower) or (
                limits.upper is not None and value > limits.upper
            ):
                return InvalidWitness(
                    failure=ValidationFailure.POSITION_LIMITS, configuration=tuple(q)
                )
        return InvalidWitness(
            failure=ValidationFailure.COLLISION,
            configuration=tuple(q),
            contacts=self._scene.contacts(q),
        )

    def states(self, a: Sequence[float], b: Sequence[float]) -> list[tuple[float, ...]]:
        """The states checked along the line from ``a`` to ``b``, both ends included."""
        n = max(1, math.ceil(max(abs(y - x) for x, y in zip(a, b, strict=True)) / self._resolution))
        return [tuple(x + (y - x) * k / n for x, y in zip(a, b, strict=True)) for k in range(n + 1)]

    def _lines(self, waypoints: Sequence[Sequence[float]]) -> tuple[int, InvalidWitness | None]:
        """Check states along each line; the checks made and the first invalid state."""
        checks = 0
        for i, (a, b) in enumerate(itertools.pairwise(waypoints)):
            line = self.states(a, b)
            for k, q in enumerate(line):
                checks += 1
                witness = self._failure(q)
                if witness is not None:
                    return checks, InvalidWitness(
                        failure=witness.failure,
                        segment=i,
                        fraction=k / (len(line) - 1),
                        configuration=q,
                        contacts=witness.contacts,
                    )
        return checks, None

    def validate_state(self, q: Sequence[float]) -> MotionValidation:
        group, joints = self._request.group, self._request.joints
        (state,) = state_subject(group, joints, q).waypoints
        witness = self._failure(state)
        return MotionValidation(
            subject=ValidationSubject.STATE,
            motion=state_identity(group, joints, state),
            intervals=0,
            validator=self.identity,
            valid=witness is None,
            witness=witness,
            checks=1,
        )

    def validate_motion(self, q0: Sequence[float], q1: Sequence[float]) -> MotionValidation:
        group, joints = self._request.group, self._request.joints
        waypoints = motion_subject(group, joints, q0, q1).waypoints
        checks, witness = self._lines(waypoints)
        return MotionValidation(
            subject=ValidationSubject.MOTION,
            motion=motion_identity(group, joints, *waypoints),
            interpolation=PathInterpolation.LINEAR,
            intervals=1,
            validator=self.identity,
            valid=witness is None,
            witness=witness,
            checks=checks,
        )

    def validate_path(self, path: GeometricPath) -> MotionValidation:
        checks, witness = self._lines(path.waypoints)
        return MotionValidation(
            subject=ValidationSubject.PATH,
            motion=path_identity(path),
            interpolation=path.interpolation,
            intervals=len(path.waypoints) - 1,
            validator=self.identity,
            valid=witness is None,
            witness=witness,
            checks=checks,
        )

    def validate_trajectory(
        self, trajectory: TimedTrajectory, path: GeometricPath | None = None
    ) -> MotionValidation:
        subject = trajectory_subject(trajectory)
        dt = self._resolution / max(trajectory.limits.effective_velocity)
        n = max(1, math.ceil(trajectory.duration / dt))
        witness = None
        checks = 0
        for k in range(n + 1):
            checks += 1
            t = trajectory.duration * k / n
            failure = self._failure(trajectory.evaluate(t)[0])
            if failure is not None:
                witness = InvalidWitness(
                    failure=failure.failure,
                    time_s=t,
                    configuration=failure.configuration,
                    contacts=failure.contacts,
                )
                break
        return MotionValidation(
            subject=ValidationSubject.TRAJECTORY,
            motion=trajectory_identity(trajectory),
            law=trajectory.law,
            intervals=len(trajectory.pieces),
            duration_s=subject.duration,
            validator=self.identity,
            valid=witness is None,
            witness=witness,
            checks=checks,
            evidence=None if path is None else path_identity(path),
        )

    def goal_distance(self, q: Sequence[float]) -> float:
        """The largest joint gap to the nearest goal configuration, continuous joints
        modulo a turn."""
        gaps = []
        for target in self._goal.configurations:
            gap = 0.0
            for value, aim, continuous in zip(q, target, self.continuous, strict=True):
                d = value - aim
                if continuous:
                    d = _wrap(d)
                gap = max(gap, abs(d))
            gaps.append(gap)
        return float(min(gaps))


def _seed(seed: int) -> None:
    """Reseed OMPL's process-wide seed generator from a request's seed. Every RNG made
    after this, the samplers', the planner's and the simplifier's, takes its seed from
    it, so a plan does not depend on what was planned before in the process. OMPL takes
    seeds > 0. Reseeding after the first RNG was made logs an error but reseeds all the
    same (RNGSeedGenerator::setSeed in OMPL 2.0.1); the error is silenced here."""
    level = ou.getLogLevel()
    ou.setLogLevel(ou.LOG_NONE)
    try:
        ou.RNG.setSeed(seed % (2**32 - 1) + 1)
    finally:
        ou.setLogLevel(level)


class _Stop:
    """When planning must end: ``abort`` returned True, or the budget ran out. Once
    either happens it stays stopped, and says which."""

    def __init__(self, deadline: float, abort: Callable[[], bool] | None) -> None:
        self._deadline = deadline
        self._abort = abort
        self.cancelled = False
        self.expired = False

    def __call__(self) -> bool:
        if not (self.cancelled or self.expired):
            if self._abort is not None and self._abort():
                self.cancelled = True
            elif time.monotonic() > self._deadline:
                self.expired = True
        return self.cancelled or self.expired


class _MotionValidator(ob.MotionValidator):  # type: ignore[misc]  # ompl is untyped
    """OMPL's motion check: the bound validator's line between two OMPL states, the
    second unwrapped to the nearer turn on each continuous joint, as OMPL's SO(2)
    interpolation moves. It stops checking, answering invalid, once planning must end."""

    def __init__(self, si: ob.SpaceInformation, problem: _Problem, stop: _Stop) -> None:
        super().__init__(si)
        self._problem = problem
        self._stop = stop

    def checkMotion(self, s1: ob.State, s2: ob.State) -> bool:
        a = self._problem.values(s1)
        b = self._problem.toward(a, self._problem.values(s2))
        validator = self._problem.validator
        for q in validator.states(a, b):
            if self._stop() or not validator.is_valid(q):
                return False
        return True


class _Problem:
    """The OMPL state space for one request's joints, and conversions between its states
    and joint values."""

    def __init__(self, validator: OmplValidator, bounds: Sequence[tuple[float, float] | None]):
        self.validator = validator
        self.continuous = validator.continuous
        self.space = ob.CompoundStateSpace()
        for joint_bounds in bounds:
            if joint_bounds is None:
                self.space.addSubspace(ob.SO2StateSpace(), 1.0)
            else:
                line = ob.RealVectorStateSpace(1)
                b = ob.RealVectorBounds(1)
                b.setLow(joint_bounds[0])
                b.setHigh(joint_bounds[1])
                line.setBounds(b)
                self.space.addSubspace(line, 1.0)

    def values(self, state: ob.State) -> tuple[float, ...]:
        """A state's joint values, continuous joints in [-pi, pi]."""
        return tuple(
            float(state[i].value) if c else float(state[i][0])
            for i, c in enumerate(self.continuous)
        )

    def state(self, q: Sequence[float]) -> ob.State:
        """A new OMPL state at ``q``, continuous joints wrapped."""
        s = self.space.allocState()
        for i, (value, c) in enumerate(zip(q, self.continuous, strict=True)):
            if c:
                s[i].value = _wrap(value)
            else:
                s[i][0] = value
        return s

    def toward(self, a: Sequence[float], b: Sequence[float]) -> tuple[float, ...]:
        """``b`` with each continuous joint moved by whole turns to within half a turn
        of ``a``: where OMPL's shortest SO(2) motion from ``a`` ends, in raw values."""
        return tuple(
            x + _wrap(y - x) if c else y for x, y, c in zip(a, b, self.continuous, strict=True)
        )


class OmplPlanner:
    """A ``Planner``: OMPL's geometric planners for configuration goals, returning a
    geometric path. It declares cancellation: ``abort`` and the budget are polled
    between OMPL's iterations and at every state a motion check visits."""

    def __init__(self, description: RobotDescription, options: OmplOptions | None = None) -> None:
        self._description = description
        self.options = options or OmplOptions()

    @property
    def name(self) -> str:
        return _name()

    @property
    def backend(self) -> str:
        return f"ompl-{version('ompl')}/{self.options.planner}"

    def capabilities(self, request: PlanningRequest) -> PlannerCapabilities:
        return PlannerCapabilities(
            goals=(GoalKind.CONFIGURATION,),
            constraints=tuple(sorted((ConstraintClass.COLLISION, ConstraintClass.POSITION_LIMITS))),
            results=(ResultForm.GEOMETRIC_PATH,),
            cancellation=True,
        )

    def validator(self, request: PlanningRequest, scene: PlanningScene) -> OmplValidator:
        return OmplValidator(self._description, request, scene, self.options.resolution)

    def _options(self) -> Diagnostic:
        return Diagnostic(code="ompl.options", message=self.options.describe())

    def _ended(
        self, request: PlanningRequest, status: PlanStatus, code: str, message: str
    ) -> PlanResult:
        return PlanResult(
            request=request,
            planner=self.name,
            backend=self.backend,
            status=status,
            diagnostics=(Diagnostic(code=code, message=message), self._options()),
        )

    def _bounds(self, request: PlanningRequest) -> list[tuple[float, float] | None] | str:
        """Each joint's position bounds, None for a continuous joint; or why a joint
        cannot be planned."""
        bounds: list[tuple[float, float] | None] = []
        for name in request.joints:
            joint = self._description.joint(name)
            if joint.kind is JointKind.CONTINUOUS:
                bounds.append(None)
                continue
            lower, upper = joint.limits.lower, joint.limits.upper
            if lower is None or upper is None or not lower < upper:
                return f"{name} is not continuous and has no finite position limits"
            bounds.append((lower, upper))
        return bounds

    def plan(
        self,
        request: PlanningRequest,
        scene: PlanningScene,
        *,
        abort: Callable[[], bool] | None = None,
    ) -> PlanResult:
        stop = _Stop(time.monotonic() + request.timeout_s, abort)
        goal = request.goal
        if not isinstance(goal, ConfigurationGoal):
            return self._ended(
                request, PlanStatus.INVALID_INPUT, "unsupported_goal", "configuration goals only"
            )
        if request.path_constraint:
            return self._ended(
                request,
                PlanStatus.INVALID_INPUT,
                "unsupported_constraint",
                "path constraints are not supported",
            )
        if (scene.group, scene.joints) != (request.group, request.joints):
            return self._ended(
                request,
                PlanStatus.INVALID_INPUT,
                "joint_mismatch",
                "the scene plans other joints than the request",
            )
        if scene.clearance_m != request.clearance_m:
            return self._ended(
                request,
                PlanStatus.INVALID_INPUT,
                "validation_mismatch",
                "the scene keeps another clearance than the request",
            )
        bounds = self._bounds(request)
        if isinstance(bounds, str):
            return self._ended(request, PlanStatus.INVALID_INPUT, "unbounded_joint", bounds)
        validator = self.validator(request, scene)
        if not validator.validate_state(request.start).valid:
            return self._ended(
                request, PlanStatus.INFEASIBLE, "start_invalid", "the start is invalid"
            )
        goals = [q for q in goal.configurations if validator.validate_state(q).valid]
        if not goals:
            return self._ended(
                request, PlanStatus.INFEASIBLE, "goals_invalid", "every goal is invalid"
            )
        if stop():
            return self._stopped(request, stop)

        # OMPL's seed generator is process-wide, so one plan at a time has OMPL; a plan
        # waiting for another polls abort, and its budget runs while it waits.
        while not _OMPL.acquire(timeout=0.01):
            if stop():
                return self._stopped(request, stop)
        try:
            searched = self._search(request, validator, bounds, goals, stop)
        finally:
            _OMPL.release()
        if isinstance(searched, PlanResult):
            return searched
        waypoints, diagnostics = searched
        path = GeometricPath(
            group=request.group,
            joints=request.joints,
            waypoints=waypoints,
        )
        report = validator.validate_path(path)
        if not report.valid:
            return self._ended(
                request,
                PlanStatus.BACKEND_FAILURE,
                "invalid_result",
                "the path OMPL found failed the validator",
            )
        return PlanResult(
            request=request,
            planner=self.name,
            backend=self.backend,
            status=PlanStatus.SUCCEEDED,
            diagnostics=tuple(diagnostics),
            path=path,
            validation=(report,),
        )

    def _search(
        self,
        request: PlanningRequest,
        validator: OmplValidator,
        bounds: Sequence[tuple[float, float] | None],
        goals: Sequence[tuple[float, ...]],
        stop: _Stop,
    ) -> PlanResult | tuple[tuple[tuple[float, ...], ...], list[Diagnostic]]:
        """OMPL's search and simplification: the path's waypoints and diagnostics, or
        the result that ends planning without one."""
        _seed(request.seed)
        problem = _Problem(validator, bounds)
        setup = og.SimpleSetup(problem.space)
        si = setup.getSpaceInformation()
        setup.setStateValidityChecker(lambda s: validator.is_valid(problem.values(s)))
        si.setMotionValidator(_MotionValidator(si, problem, stop))
        setup.setStartState(problem.state(request.start))
        targets = ob.GoalStates(si)
        for q in goals:
            targets.addState(problem.state(q))
        setup.setGoal(targets)
        setup.setPlanner(PLANNERS[self.options.planner](si))
        setup.solve(ob.PlannerTerminationCondition(stop))
        if stop.cancelled:
            return self._stopped(request, stop)
        if not setup.haveExactSolutionPath():
            if stop.expired:
                return self._stopped(request, stop)
            return self._ended(
                request,
                PlanStatus.BACKEND_FAILURE,
                "no_solution",
                f"OMPL ended {setup.getLastPlannerStatus().asString()} before the budget ran out",
            )
        found = og.PathGeometric(setup.getSolutionPath())
        diagnostics = [self._options()]
        if self.options.simplify != "off":
            simplified = og.PathGeometric(found)
            simplifier = og.PathSimplifier(si)
            if self.options.simplify == "full":
                simplifier.simplify(simplified, ob.PlannerTerminationCondition(stop))
            else:
                simplifier.reduceVertices(simplified)
                simplifier.collapseCloseVertices(simplified)
            if stop.cancelled:
                return self._stopped(request, stop)
            if stop.expired:
                diagnostics.append(
                    Diagnostic(
                        code="ompl.simplify_skipped",
                        message="the budget ran out while simplifying; the path is unsimplified",
                    )
                )
            else:
                found = simplified
        return self._waypoints(request, problem, found), diagnostics

    def _waypoints(
        self,
        request: PlanningRequest,
        problem: _Problem,
        found: og.PathGeometric,
    ) -> tuple[tuple[float, ...], ...]:
        """OMPL's path in raw joint values: from the request's exact start, each
        continuous joint moving as OMPL's SO(2) interpolation does. It ends at the goal
        configuration OMPL reached, a continuous joint possibly whole turns from where
        the goal put it."""
        waypoints = [tuple(request.start)]
        for s in found.getStates()[1:]:
            waypoints.append(problem.toward(waypoints[-1], problem.values(s)))
        return tuple(waypoints)

    def _stopped(self, request: PlanningRequest, stop: _Stop) -> PlanResult:
        if stop.cancelled:
            return self._ended(request, PlanStatus.CANCELLED, "cancelled", "abort returned True")
        return self._ended(
            request,
            PlanStatus.TIMEOUT,
            "budget_spent",
            f"the {request.timeout_s:g} s budget ran out before a solution",
        )
