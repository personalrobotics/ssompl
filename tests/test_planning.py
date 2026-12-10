"""What the conformance kit does not ask: a continuous joint that starts outside
[-pi, pi] and must cross the wrap, and a goal set whose first configuration is invalid.

The kit (conformance/) is the primary evidence. Its continuous-joint case starts that
joint at 0, so it never sees a start that OMPL's SO(2) space would wrap, and every kit
goal has a single configuration. Each test writes the PlanResult it judged to
``artifacts/<test>/plan-result.json``. The plan is seeded, so the file is the same on
every run on one platform.
"""

from __future__ import annotations

import dataclasses
import itertools
import math
import shutil
from pathlib import Path

from ssrobot import ConfigurationGoal, PlanResult, PlanStatus, RobotDescription, dumps, load_package
from ssrobot.planner_conformance import GOAL, START, THROUGH_PILLAR, reference_package
from ssrobot.planner_conformance.world import AnalyticPlanningScene, reference_snapshot
from ssrobot.planning_contracts import build_request

from ssompl import OmplPlanner

ARTIFACTS = Path(__file__).resolve().parents[1] / "artifacts"

CLEARANCE_M = 0.02
WRIST_3 = 5
"""wrist_3's index in the arm's joints."""


def _plan(
    name: str,
    description: RobotDescription,
    start: tuple[float, ...],
    goals: tuple[tuple[float, ...], ...],
) -> PlanResult:
    snapshot = reference_snapshot(description, start)
    request = build_request(
        description,
        snapshot,
        component="arm",
        group="arm",
        frame=None,
        goal=ConfigurationGoal(configurations=goals),
        clearance_m=CLEARANCE_M,
    )
    request = dataclasses.replace(request, seed=3, timeout_s=60.0)
    scene = AnalyticPlanningScene(description, snapshot, clearance_m=CLEARANCE_M)
    result = OmplPlanner(description).plan(request, scene)
    out = ARTIFACTS / name
    out.mkdir(parents=True, exist_ok=True)
    (out / "plan-result.json").write_text(dumps(result) + "\n")
    return result


def _with(q: tuple[float, ...], index: int, value: float) -> tuple[float, ...]:
    return (*q[:index], value, *q[index + 1 :])


def test_continuous_joint_crosses_the_wrap_from_a_start_outside_a_turn(tmp_path: Path) -> None:
    # wrist_3 continuous, as the kit's continuous_joint case declares it.
    root = tmp_path / "continuous"
    shutil.copytree(reference_package().root, root)
    model = root / "arm.xml"
    old = '<joint name="wrist_3" class="wrist"/>'
    assert model.read_text().count(old) == 1
    model.write_text(
        model.read_text().replace(old, '<joint name="wrist_3" class="wrist" limited="false"/>')
    )
    description = load_package(root).description
    # 3 + 2 pi is 3 rad a turn up; -3 rad is 0.28 rad on, across the wrap at pi.
    start = _with(START, WRIST_3, 3.0 + 2 * math.pi)
    goal = _with(GOAL, WRIST_3, -3.0)

    result = _plan("continuous_wrap", description, start, (goal,))

    assert result.status is PlanStatus.SUCCEEDED, result.diagnostics
    assert result.path is not None
    waypoints = result.path.waypoints
    assert waypoints[0] == start
    for a, b in itertools.pairwise(waypoints):
        # Each line moves the joint the way OMPL's SO(2) interpolation does: the short way.
        assert abs(b[WRIST_3] - a[WRIST_3]) <= math.pi
    end = waypoints[-1][WRIST_3]
    assert abs(math.remainder(end - goal[WRIST_3], 2 * math.pi)) <= 1e-9
    assert waypoints[-1][:WRIST_3] == goal[:WRIST_3]


def test_an_invalid_goal_configuration_is_passed_over_for_a_valid_one() -> None:
    description = reference_package().description

    result = _plan("goal_set", description, START, (THROUGH_PILLAR, GOAL))

    assert result.status is PlanStatus.SUCCEEDED, result.diagnostics
    assert result.path is not None
    assert result.path.waypoints[-1] == GOAL
