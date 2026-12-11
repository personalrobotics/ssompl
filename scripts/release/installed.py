"""After publication: ssompl installed from the index passes its boundary check, verifies the
committed conformance report, and runs the README example.

Usage: python scripts/release/installed.py RELEASE_REPORT_JSON PUBLISHED_JSON RUN_DIR

RUN_DIR holds the checks the release workflow ran in a fresh environment that installed
ssompl from the index: ``boundary.json`` (scripts/check_boundary.py --installed),
``conformance.json`` (scripts/release/conformance.py), and
``readme-example/readme-example.json`` (scripts/release/readme_example.py). Checks that
the index's files are the report's (PUBLISHED_JSON, from scripts/release/published.py),
that each check passed with the released version installed, and adds the results to the
release report. Standard library only.
"""

from __future__ import annotations

import json
import os
import sys
from pathlib import Path
from typing import Any


def _load(path: Path) -> Any:
    if not path.is_file():
        raise SystemExit(f"missing {path}")
    return json.loads(path.read_text())


def main(report_path: str, published_path: str, run_dir: str) -> None:
    report = json.loads(Path(report_path).read_text())
    published = json.loads(Path(published_path).read_text())
    if published["version"] != report["version"] or published["files"] != report["artifacts"]:
        raise SystemExit(
            f"the index's files {published} are not the report's {report['artifacts']}"
        )
    run = Path(run_dir)
    boundary = _load(run / "boundary.json")
    if boundary["failures"] or boundary["from_checkout"]:
        raise SystemExit(f"the boundary from the index failed: {boundary['failures']}")
    conformance = _load(run / "conformance.json")
    example = _load(run / "readme-example" / "readme-example.json")
    for what, ran in (
        ("the conformance check", conformance["distributions"].get("ssompl")),
        ("the README example", example["distributions"].get("ssompl")),
    ):
        if ran != report["version"]:
            raise SystemExit(f"{what} ran ssompl {ran}, not {report['version']}")
    if not conformance["verified"]:
        raise SystemExit("the committed conformance report did not verify from the index")
    if not example["matches_readme"]:
        raise SystemExit("the README example from the index did not print what README.md states")
    report["installed_from_index"] = {
        "index": os.environ.get("INDEX", report["index"]),
        "version": report["version"],
        "python": example["python"],
        "boundary": boundary,
        "conformance": conformance,
        "readme_example": example,
        "index_files": published["files"],
    }
    Path(report_path).write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    print(json.dumps(report["installed_from_index"], indent=2))


if __name__ == "__main__":
    main(*sys.argv[1:])
