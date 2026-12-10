# Changelog

Each release's changes to the public surface. A release's section names its known
limitations.

## Unreleased

The first adapter: OMPL 2.0.1's geometric planners behind ssrobot's planner contract,
as its own distribution (personalrobotics/ssrobot#261).

- `OmplPlanner` plans to configuration goals, any one of several, and returns a
  geometric path. It declares `collision` and `position_limits`, `geometric_path`
  results, and cancellation. Pose, offset and TSR goals and TSR path constraints are
  not declared.
- OMPL plans in a compound state space: a bounded line per limited joint, SO(2) per
  continuous joint. The path is returned in raw joint values from the request's exact
  start.
- `OmplValidator`, the bound validator, checks states at most `resolution` apart in
  every joint with the planning scene, and OMPL's own state and motion checks apply
  the same rule.
- `OmplOptions`: `planner` (`RRTConnect`, the only one, which the committed conformance report covers), `simplify` (`off`,
  `reduce`, the default, or `full`) and `resolution` (0.01). Every result records them
  in its `backend` and an `ompl.options` diagnostic.
- Each plan reseeds OMPL's seed generator from the request's seed, so plans repeat.
- `make(package, manipulator)`, the conformance kit's factory.
- `conformance/planner-conformance-report.json`: the kit's report, generated on Linux.
  Every applicable check passes.
- `scripts/check_boundary.py`: importing and planning load no MuJoCo, and the
  distribution requires only `ssrobot[planning]` and `ompl`.

### Known limitations

- **No ssrobot release has what ssompl needs.** The planner conformance kit and
  `PlannerCapabilities.cancellation` are on ssrobot's main branch (31eb22c) but in no
  PyPI release; ssrobot 0.1.1 has neither, and `capabilities` fails on it. The declared
  range `ssrobot[planning]>=0.1.1,<0.2` admits 0.1.1 because that commit still reports
  version 0.1.1. Development and CI take ssrobot from that commit. The floor rises to
  the first ssrobot release that has both.
- **Python 3.11 to 3.13 only**: `ompl==2.0.1` has no wheels for 3.14.
- **One plan at a time per process.** OMPL's seed generator is process-wide, so ssompl
  plans hold a process lock from reseeding until the path is simplified. Planners on
  ssrobot's worker threads take turns, and a plan's budget runs while it waits.
- **Validity is the scene's, one state at a time.** ssompl does not use a scene's
  native checker; in the reference world a plan checks a few thousand states, each
  about 0.5 ms.
- **Discrete validation.** Like any `joint_max_subdivision` validator, nothing is
  claimed between checked states.
