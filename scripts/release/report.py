"""The release report: what a release run verified, and exactly what it will upload.

Usage: python scripts/release/report.py ARTIFACTS_DIR OUT_JSON

ARTIFACTS_DIR holds the run's artifacts, one directory each (as actions/download-artifact
writes them). Reads VERSION, TAG, and INDEX (the guard's decision) and GitHub's run
variables from the environment. Refuses unless every check that installed ssompl
installed the wheel or sdist that will be uploaded, and each check reported and passed.
The report names the source commit, the artifacts and their hashes, the declared
dependencies and the versions each check installed, the boundary reports, the committed
conformance report's verification, the README example's output, the resolution on each
supported Python and platform, and the known limitations from CHANGELOG.md. Standard
library only.
"""

from __future__ import annotations

import hashlib
import json
import os
import re
import sys
import tomllib
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
INDEX_URLS = {
    "testpypi": "https://test.pypi.org/project/ssompl/",
    "pypi": "https://pypi.org/project/ssompl/",
}


def _load(path: Path) -> Any:
    if not path.is_file():
        raise SystemExit(f"missing {path}")
    return json.loads(path.read_text())


def _same(where: str, got: object, expected: dict[str, str]) -> None:
    if got != expected:
        raise SystemExit(f"{where} checked {got}, not {expected}")


def _checks(where: str, run: Path, version: str) -> dict[str, Any]:
    """The boundary, conformance, and README example reports one install wrote to ``run``,
    each passed with ssompl ``version`` installed."""
    boundary = _load(run / "boundary.json")
    if boundary["failures"] or boundary["from_checkout"]:
        raise SystemExit(f"{where}: the boundary check failed: {boundary['failures']}")
    conformance = _load(run / "conformance.json")
    if not conformance["verified"]:
        raise SystemExit(f"{where}: the committed conformance report did not verify")
    example = _load(run / "readme-example" / "readme-example.json")
    if not example["matches_readme"]:
        raise SystemExit(f"{where}: the README example did not print what README.md states")
    for what, ran in (
        ("the conformance check", conformance["distributions"].get("ssompl")),
        ("the README example", example["distributions"].get("ssompl")),
    ):
        if ran != version:
            raise SystemExit(f"{where}: {what} ran ssompl {ran}, not {version}")
    return {"boundary": boundary, "conformance": conformance, "readme_example": example}


def _limitations(version: str, index: str) -> tuple[str, list[str]]:
    """The changelog section's heading, and the bullets under its "Known limitations".

    A release or release candidate reads its version's section. A run that publishes
    nothing reads ``## Unreleased`` when the version has no section yet.
    """
    base = re.sub(r"(rc|\.dev)\d+$", "", version)
    text = (ROOT / "CHANGELOG.md").read_text()
    section = re.search(rf"^(## {re.escape(base)} — .*?)$(.*?)(?=^## |\Z)", text, re.M | re.S)
    if section is None and index == "none":
        section = re.search(r"^(## Unreleased)$(.*?)(?=^## |\Z)", text, re.M | re.S)
    if section is None:
        raise SystemExit(f"CHANGELOG.md has no section for {base}")
    known = re.search(r"^### Known limitations$(.*?)(?=^#|\Z)", section.group(2), re.M | re.S)
    if known is None:
        raise SystemExit(f"CHANGELOG.md's {section.group(1)!r} names no known limitations")
    items = re.split(r"^- ", known.group(1).strip(), flags=re.M)
    return section.group(1), [" ".join(item.split()) for item in items if item.strip()]


def main(artifacts_dir: str, out: str) -> None:
    root = Path(artifacts_dir)
    version, tag, index = os.environ["VERSION"], os.environ.get("TAG", ""), os.environ["INDEX"]
    sums = dict(
        line.split()[::-1] for line in (root / "dist" / "SHA256SUMS").read_text().splitlines()
    )
    wheel, sdist = f"ssompl-{version}-py3-none-any.whl", f"ssompl-{version}.tar.gz"
    for name in (wheel, sdist):
        if hashlib.sha256((root / "dist" / name).read_bytes()).hexdigest() != sums.get(name):
            raise SystemExit(f"{name} does not match SHA256SUMS")
    the_wheel = {"wheel": wheel, "sha256": sums[wheel]}
    the_sdist = {"sdist": sdist, "sha256": sums[sdist]}

    # CI's wheel job, once per Python it covers.
    wheel_checks: dict[str, Any] = {}
    for installed in sorted(root.glob("installed-wheel-py*")):
        _same(installed.name, _load(installed / "installed-wheel.json"), the_wheel)
        python = installed.name.removeprefix("installed-wheel-py")
        wheel_checks[python] = _checks(f"the wheel on Python {python}", installed, version)
    if not wheel_checks:
        raise SystemExit("no installed-wheel-py* artifact: the wheel was not checked")

    checked = root / "sdist-check"
    sdist_check = _load(checked / "sdist.json")
    _same("the sdist check", sdist_check["sdist"], the_sdist)
    sdist_checks = {"python": sdist_check["python"], **_checks("the sdist", checked, version)}

    resolution = _load(root / "resolve" / "resolve.json")
    _same("the resolution check", resolution["wheel"], the_wheel)
    readme = _load(root / "readme" / "readme.json")
    if readme["failures"]:
        raise SystemExit(f"the README as PyPI shows it has failures: {readme['failures']}")

    project = tomllib.loads((ROOT / "pyproject.toml").read_text())["project"]
    section, limitations = _limitations(version, index)
    server, repo, run = (
        os.environ.get(k, "") for k in ("GITHUB_SERVER_URL", "GITHUB_REPOSITORY", "GITHUB_RUN_ID")
    )
    report = {
        "tag": tag,
        "commit": os.environ.get("GITHUB_SHA", ""),
        "version": version,
        "run": f"{server}/{repo}/actions/runs/{run}" if run else "",
        "artifacts": {name: sums[name] for name in (wheel, sdist)},
        "compatibility": {
            "requires_python": project["requires-python"],
            "dependencies": project["dependencies"],
            "resolved": resolution["resolved"],
        },
        "checks": {
            "wheel": {"wheel": the_wheel, "python": wheel_checks},
            "sdist": {"sdist": the_sdist, **sdist_checks},
            "readme": {"images": len(readme["images"]), "links": len(readme["links"])},
        },
        "known_limitations": limitations,
        "known_limitations_from": section,
        "index": index,
        "index_url": INDEX_URLS[index] + f"{version}/" if index in INDEX_URLS else "",
    }
    Path(out).write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    print(json.dumps({k: report[k] for k in ("tag", "version", "index", "artifacts")}, indent=2))


if __name__ == "__main__":
    main(*sys.argv[1:])
