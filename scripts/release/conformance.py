"""Verify the committed conformance report with an installed ssompl, outside the checkout.

Usage: python3 scripts/release/conformance.py PYTHON CONFORMANCE_DIR OUT_JSON

PYTHON is the interpreter of an environment that installed ssompl, with the ssrobot and
OMPL it requires, and nothing from this checkout. Runs ssrobot's planner conformance kit
there with ``--check CONFORMANCE_DIR`` (``PYTHON -I``, from an empty directory): it
regenerates the report twice and requires the committed one's outcomes and identity,
none failed, and the two regenerations byte-identical. Writes OUT_JSON: whether it
verified, its output, the committed report's sha256 and what it names, the interpreter's
version, and the versions of ssompl, ssrobot and ompl it ran. Exits non-zero unless it
verified. Standard library only.
"""

from __future__ import annotations

import hashlib
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

REPORT = "planner-conformance-report.json"
COMMAND = ["--adapter", "ssompl:make", "--processor", "rest_to_rest"]

INVENTORY = """
import json, platform
from importlib.metadata import version
print(json.dumps({"python": platform.python_version(),
                  "distributions": {n: version(n) for n in ("ssompl", "ssrobot", "ompl")}}))
"""


def main(python: str, conformance_dir: str, out: str) -> None:
    python = os.path.abspath(python)  # not resolved: a venv's python is a symlink
    committed = Path(conformance_dir).resolve()
    report = json.loads((committed / REPORT).read_text())
    with tempfile.TemporaryDirectory() as empty:
        run = subprocess.run(
            [python, "-I", "-m", "ssrobot.planner_conformance", *COMMAND, "--check", committed],
            cwd=empty,
            capture_output=True,
            text=True,
            check=False,
        )
    print(run.stdout, run.stderr, sep="\n")
    inventory = json.loads(
        subprocess.run(
            [python, "-I", "-c", INVENTORY], capture_output=True, text=True, check=True
        ).stdout
    )
    output = run.stdout.splitlines()
    result = {
        "command": ["python", "-m", "ssrobot.planner_conformance", *COMMAND, "--check"],
        "exit": run.returncode,
        "verified": run.returncode == 0 and output[-1:] == ["verified"],
        "output": output,
        "committed": {
            "sha256": hashlib.sha256((committed / REPORT).read_bytes()).hexdigest(),
            "ssrobot": report["ssrobot"],
            "adapter_distribution": report["adapter_distribution"],
            "planner": report["planner"],
            "outcomes": {c["name"]: c["outcome"] for c in report["checks"]},
        },
        "python": inventory["python"],
        "distributions": inventory["distributions"],
    }
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    Path(out).write_text(json.dumps(result, indent=2) + "\n")
    if not result["verified"]:
        raise SystemExit(f"the committed conformance report did not verify (exit {run.returncode})")
    print(f"OK: the committed conformance report verifies with ssompl {result['distributions']}")


if __name__ == "__main__":
    main(*sys.argv[1:])
