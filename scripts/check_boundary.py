"""Check ssompl's dependency boundary: it never imports MuJoCo, and its distribution
requires only ssrobot's planning extra and OMPL.

Three checks, each import in a fresh interpreter so modules this script loads do not
count:

- Importing ssompl, and planning one request with it in the conformance kit's reference
  world, loads no forbidden top-level module.
- No module under ``ssompl`` names a forbidden module in an ``import`` statement.
- The distribution's requirements are exactly ``ssrobot`` (with no extra but
  ``planning``) and ``ompl``.

With ``--installed``, it also requires ssompl to come from an installed wheel, not this
checkout, and MuJoCo to be absent from the environment: the base install did not pull
it in.

    uv run python scripts/check_boundary.py [--installed] [--report PATH]
"""

from __future__ import annotations

import argparse
import ast
import importlib.util
import json
import re
import subprocess
import sys
from importlib.metadata import requires
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

FORBIDDEN = ("mujoco",)
"""Top-level modules ssompl must never load."""

ALLOWED_REQUIREMENTS = {"ssrobot": {"planning"}, "ompl": set()}
"""Each requirement the distribution may declare, and the extras it may ask of it."""

PROBE = """
import json, sys
import ssompl
loaded = sorted({name.split(".")[0] for name in sys.modules})
print(json.dumps({"loaded": loaded, "file": ssompl.__file__}))
"""

PLAN_PROBE = """
import json, sys
from ssrobot import ConfigurationGoal
from ssrobot.planner_conformance import GOAL, START, reference_package
from ssrobot.planner_conformance.world import AnalyticPlanningScene, reference_snapshot
from ssrobot.planning_contracts import build_request
import ssompl
package = reference_package()
description = package.description
snapshot = reference_snapshot(description, START)
request = build_request(description, snapshot, component="arm", group="arm", frame=None,
                        goal=ConfigurationGoal(configurations=(GOAL,)), clearance_m=0.02)
scene = AnalyticPlanningScene(description, snapshot, clearance_m=0.02)
result = ssompl.make(package, "arm").plan(request, scene)
loaded = sorted({name.split(".")[0] for name in sys.modules})
print(json.dumps({"loaded": loaded, "status": result.status.value}))
"""


def probe(code: str) -> dict[str, object]:
    """What a fresh interpreter running ``code`` prints, as JSON."""
    run = subprocess.run([sys.executable, "-P", "-c", code], capture_output=True, text=True)
    if run.returncode != 0:
        raise RuntimeError(f"the probe failed:\n{run.stderr}")
    found: dict[str, object] = json.loads(run.stdout.strip().splitlines()[-1])
    return found


def source_imports(package: Path) -> list[str]:
    """Every forbidden module an import statement under ``package`` names."""
    found = []
    for path in sorted(package.rglob("*.py")):
        for node in ast.walk(ast.parse(path.read_text(), filename=str(path))):
            if isinstance(node, ast.Import):
                names = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom) and node.module and node.level == 0:
                names = [node.module]
            else:
                continue
            for name in names:
                if name.split(".")[0] in FORBIDDEN:
                    found.append(f"{path.name}:{node.lineno} imports {name}")
    return found


_REQUIREMENT = re.compile(r"^\s*([A-Za-z0-9_.-]+)\s*(?:\[([^\]]*)\])?")


def requirement_failures(every: list[str]) -> list[str]:
    failures = []
    for requirement in every:
        if ";" in requirement and "extra ==" in requirement.split(";", 1)[1]:
            continue  # ssompl declares no extras; an optional one is not the base install
        match = _REQUIREMENT.match(requirement)
        assert match is not None, requirement
        name = match.group(1).lower()
        extras = {e.strip() for e in (match.group(2) or "").split(",") if e.strip()}
        if name not in ALLOWED_REQUIREMENTS:
            failures.append(f"the distribution requires {name}")
        elif extras - ALLOWED_REQUIREMENTS[name]:
            failures.append(f"the distribution requires {name} extras {sorted(extras)}")
    return failures


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--installed", action="store_true", help="require an installed wheel")
    parser.add_argument("--report", type=Path, help="write the findings as JSON")
    args = parser.parse_args()

    imported = probe(PROBE)
    planned = probe(PLAN_PROBE)
    failures = [
        f"{what} loads {name}"
        for what, found in (("importing ssompl", imported), ("planning with ssompl", planned))
        for name in FORBIDDEN
        if name in list(found["loaded"])  # type: ignore[call-overload]
    ]
    if planned["status"] != "succeeded":
        failures.append(f"the probe's plan ended {planned['status']}, not succeeded")
    location = Path(str(imported["file"])).resolve()
    failures += source_imports(location.parent)
    from_checkout = location.is_relative_to(ROOT / "src")
    if args.installed:
        if from_checkout:
            failures.append(f"ssompl was imported from the checkout: {location}")
        failures += [
            f"{name} is installed"
            for name in FORBIDDEN
            if importlib.util.find_spec(name) is not None
        ]
    every = list(requires("ssompl") or [])
    failures += requirement_failures(every)

    report = {
        "ssompl": str(location),
        "from_checkout": from_checkout,
        "requires": every,
        "loaded_importing": imported["loaded"],
        "loaded_planning": planned["loaded"],
        "forbidden": list(FORBIDDEN),
        "failures": failures,
    }
    if args.report is not None:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, indent=2) + "\n")
    for failure in failures:
        print(f"FAIL: {failure}")
    if not failures:
        print(f"OK: ssompl from {location} imports and plans without {', '.join(FORBIDDEN)}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
