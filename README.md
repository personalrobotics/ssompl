# ssompl

[OMPL](https://ompl.kavrakilab.org)'s sampling-based planners behind
[ssrobot](https://github.com/personalrobotics/ssrobot)'s planner contract. An application
plans with ssompl exactly as it plans with any other ssrobot planner: it builds a neutral
`PlanningRequest`, and ssrobot negotiates, prepares, validates and executes the result.
Nothing in the application branches on the planner beyond constructing it.

ssompl plans to configuration goals and returns a geometric path. ssrobot's rest-to-rest
processor times the path. Every result carries the report of the validator that ssrobot
asks again when it prepares the motion.

## Stability

ssompl is 0.x and unreleased. Its options and names may change in any 0.x minor
release. What ssompl declares to ssrobot, and what the conformance kit checks, is the
contract; the paths OMPL finds are not.

## Install

```sh
pip install "ssompl @ git+https://github.com/personalrobotics/ssompl"
```

ssompl requires Python 3.11 to 3.13, `ompl==2.0.1` from PyPI (BSD, with wheels for
macOS 15 and later and manylinux), and `ssrobot[planning]`. It does not install or
import MuJoCo.

Until ssrobot publishes a release with the planner conformance kit and
`PlannerCapabilities.cancellation`, install ssrobot from the commit ssompl is developed
against (see the CHANGELOG's known limitations):

```sh
pip install "ssrobot[planning] @ git+https://github.com/personalrobotics/ssrobot@31eb22c1fafe1315b5c5a81971eae33ab22c08d8"
```

## Use

`make(package, manipulator)` builds a planner for a robot package with the default
options. It is also the conformance kit's factory. Build an `OmplPlanner` directly to
choose options. This plans in the conformance kit's reference world and prepares the
result for 8 ms linear waypoints:

```python
from ompl import util as ou
from ssrobot import ConfigurationGoal, TrajectoryContract, TrajectoryInterpolation, prepare
from ssrobot.planner_conformance import GOAL, START, reference_package
from ssrobot.planner_conformance.world import AnalyticPlanningScene, reference_snapshot
from ssrobot.planning import RestToRestProcessor
from ssrobot.planning_contracts import build_request, negotiate, planned

from ssompl import OmplOptions, OmplPlanner

ou.setLogLevel(ou.LOG_WARN)  # OMPL logs each plan's progress to stdout by default
package = reference_package()
description = package.description
planner = OmplPlanner(description, OmplOptions(planner="RRTConnect", simplify="reduce"))
processor = RestToRestProcessor()

snapshot = reference_snapshot(description, START)
request = build_request(
    description,
    snapshot,
    component="arm",
    group="arm",
    frame=None,
    goal=ConfigurationGoal(configurations=(GOAL,)),
    clearance_m=0.02,
)
negotiate(request, planner.capabilities(request), processor)
scene = AnalyticPlanningScene(description, snapshot, clearance_m=request.clearance_m)

result = planned(planner, request, scene)
prepared = prepare(
    result,
    scene,
    validator=planner.validator(request, scene),
    description=description,
    contract=TrajectoryContract(
        period_ns=8_000_000, interpolation=TrajectoryInterpolation.LINEAR, fixed_period=True
    ),
    processor=processor,
)
print(result.status.value, result.backend)
print(result.diagnostics[0].message)
```

It prints:

```text
succeeded ompl-2.0.1/RRTConnect
planner=RRTConnect; simplify=reduce; resolution=0.01
```

In an application, `ctx.execute(result, planner=planner, processor=processor)` prepares
and executes it against the live runtime.

## What it declares

| Capability | Declared |
| --- | --- |
| Goals | `configuration`: any one of several goal configurations |
| Constraints it validates | `collision`, `position_limits`; the processor validates `velocity_limits` and `acceleration_limits` |
| Results | `geometric_path` only; time it with a processor such as `RestToRestProcessor` |
| Cancellation | Yes: `abort` and the time budget are polled between OMPL's iterations and at every state a motion check visits |

Pose, offset and TSR goals, and TSR path constraints, are not declared. ssrobot refuses
a request for them before planning, the conformance kit reports them `not_applicable`,
and `plan` answers one with `invalid_input` (`unsupported_goal` or
`unsupported_constraint`), never an exception.

**The state space.** OMPL plans in a compound space with one subspace per joint: a
bounded line for a joint with position limits, and SO(2) for a continuous joint. The
position limits come from the robot description, since a request restates only the
velocity and acceleration limits. A joint that is neither continuous nor bounded is
`invalid_input` (`unbounded_joint`). The returned path is in raw joint values: it starts
at the request's exact start, and each continuous joint moves the short way between
waypoints, as OMPL's SO(2) interpolation does. It ends at the goal configuration, a
continuous joint possibly whole turns away, which `goal_distance` measures modulo a
turn.

**Validity.** OMPL's state and motion checks and the bound validator (`OmplValidator`)
apply one rule: states along straight joint-space lines at most `resolution` apart in
every joint, each asked of the planning scene's `is_valid`. The scene checks the
position limits and disallowed contact at the request's clearance, honoring the robot's
allowed contacts. The found path is validated again by the validator, and that report
is the result's evidence. The validator's policy is `joint_max_subdivision`, a discrete
guarantee that records its resolution.

**Statuses.**

| Status | Code | When |
| --- | --- | --- |
| `succeeded` | | A path, with the validator's valid report |
| `infeasible` | `start_invalid`, `goals_invalid` | The start, or every goal configuration, is invalid |
| `timeout` | `budget_spent` | `timeout_s` ran out before OMPL found an exact solution |
| `cancelled` | `cancelled` | `abort` returned True |
| `invalid_input` | `unsupported_goal`, `unsupported_constraint`, `joint_mismatch`, `validation_mismatch`, `unbounded_joint` | The request cannot be planned as given |
| `backend_failure` | `no_solution`, `invalid_result` | OMPL stopped without a solution inside the budget, or its path failed the validator |

## Options

`OmplOptions` holds the `ompl` backend's options. Every result records them, success or
not: its `backend` is `ompl-<version>/<planner>`, and an `ompl.options` diagnostic
lists them all.

| Option | Default | Meaning |
| --- | --- | --- |
| `planner` | `"RRTConnect"` | The OMPL geometric planner: only `RRTConnect`, the one the committed conformance report covers |
| `simplify` | `"reduce"` | `"off"`; `"reduce"`, OMPL's `reduceVertices` then `collapseCloseVertices`; or `"full"`, OMPL's `PathSimplifier.simplify` |
| `resolution` | `0.01` | The largest change of any joint between checked states, in joint units; recorded in the validator's policy |

`"full"` simplification finds shorter paths but checks several times as many states.
In the reference world it took 2.6 to 4.9 s a plan on an Apple M-series laptop, against
0.1 to 0.3 s for `"reduce"`, so a default `"full"` would leave little of the kit's 10 s
budget on a slower machine. If the budget runs out or `abort` returns True while
simplifying, the unsimplified path is returned, with an `ompl.simplify_skipped`
diagnostic, never a partly simplified one.

## Seeds and repeatability

Each plan reseeds OMPL's process-wide seed generator from the request's `seed` before it
builds the state space, the planner and the simplifier, so every OMPL RNG a plan uses is
seeded from it. A request therefore gets the same plan whatever was planned before it in
the process, and in another process. A plan depends on time only when the budget runs
out. Because the seed generator is process-wide, ssompl plans take turns with OMPL,
under one process lock, from reseeding until the path is simplified: planners on
ssrobot's worker threads stay repeatable, and a plan's budget runs while it waits.

## Conformance

`conformance/planner-conformance-report.json` is ssrobot's planner conformance kit run
against `ssompl:make` with the rest-to-rest processor, on Linux. Every applicable check
passes; the four region checks (pose, offset and TSR goals, path constraints) are not
applicable. Regenerate and verify it from a clean environment, from the repository
root:

```sh
uv build --wheel --out-dir dist
uv venv --no-project --python 3.13 clean
uv pip install --python clean dist/ssompl-*.whl \
  "ssrobot[planning] @ git+https://github.com/personalrobotics/ssrobot@31eb22c1fafe1315b5c5a81971eae33ab22c08d8"
clean/bin/python -m ssrobot.planner_conformance --adapter ssompl:make --processor rest_to_rest --out conformance
clean/bin/python -m ssrobot.planner_conformance --adapter ssompl:make --processor rest_to_rest --check conformance
```

`--check` regenerates the report twice and requires the same outcomes as the committed
one, none failed, and the two regenerations byte-identical. CI runs it on Linux and
macOS, from the checkout and from the built wheel. The committed report was generated
from the built wheel on Linux x86_64 with Python 3.13; Python 3.11 there, and Python
3.11 and 3.13 on macOS arm64, gave the same bytes.

`scripts/check_boundary.py` checks that importing ssompl and planning with it load no
MuJoCo, that no ssompl module imports it, and that the distribution requires only
`ssrobot[planning]` and `ompl`. With `--installed` it also requires MuJoCo to be absent
from the environment.

## Development

```sh
uv sync
uv run ruff format --check . && uv run ruff check . && uv run mypy
uv run pytest
uv run python scripts/check_boundary.py
```

The tests write the plans they judge to `artifacts/`.

## License

MIT. OMPL is BSD-licensed.
