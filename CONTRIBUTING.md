# Contributing

Setup and the checks CI runs are in the README's *Development* section. CI also builds
the sdist and wheel once, checks the wheel's long description as PyPI will show it, and
runs the boundary check, the committed conformance report and the README's example from
the built wheel in clean environments:

```sh
uv build --out-dir dist
uv run --no-project --with "readme-renderer[md]==44.0" python scripts/release/check_readme.py dist
```

## Releasing

Releases are tag-driven (`.github/workflows/release.yml`):

- A `vX.Y.ZrcN` tag verifies, publishes to TestPyPI, and installs the release back from
  there.
- A `vX.Y.Z` tag verifies, publishes to PyPI, installs the release back from there, then
  creates the GitHub Release with the files, their checksums (`SHA256SUMS`), and the
  release report.
- A manual run verifies only, and publishes a pre-release to TestPyPI only when asked.

To release, in a pull request:

1. Set the version in `pyproject.toml`.
2. Relock (`uv lock`).
3. Regenerate `conformance/` with the commands in the README's *Conformance* section.
   The report names ssompl's version, so `--check` refuses a report of another version.
4. Name CHANGELOG.md's `## Unreleased` for the version, keeping its
   `### Known limitations`: `## X.Y.Z — Unreleased` for a release candidate, whose
   report reads that section, and `## X.Y.Z — YYYY-MM-DD` for a release.

After it merges, tag that commit on `main` with an annotated tag
(`git tag -a vX.Y.Z[rcN]`) and push the tag. The guard refuses a tag that is not
annotated, is not `v` plus the version, lacks its CHANGELOG section, or names a version
the index already has; a release's tag must also be on `main`. Each publish job waits in
its protected environment (`testpypi` or `pypi`) until a maintainer approves it.

Verification is CI itself (`ci.yml`) on the tagged commit. It builds the sdist and the
wheel once, and every check that installs ssompl installs that wheel. The sdist is then
installed and checked, and `ssompl` is resolved from released wheels for every supported
Python on Linux x86-64 and macOS 15 arm64. The publish jobs upload those verified bytes,
never a rebuild, with Trusted Publishing: no stored token. The install back from the
index uses Python 3.11, since `ompl==2.0.1` has no wheels for 3.14.
