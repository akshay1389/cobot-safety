# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- Apache License 2.0 (`LICENSE`), matching the license declared in
  `pyproject.toml` and the README.

## [0.1.0] - 2026-05-30

### Added
- Core geometric safety enforcement engine (`cobot_safety.enforce`):
  - `enforce_safety()` — hard-constraint pass that validates and relocates
    pick-and-place steps after any planner, or marks them `skip=True` when no
    safe path exists. Supports cluster-aware relocation by object category.
  - Geometry primitives: `point_in_polygon`, `in_any_zone`,
    `segments_intersect`, `path_crosses_any_zone`.
  - Zone construction: `make_safety_polygon`.
  - Safe-area helpers: `compute_safe_area`, `generate_grid_positions`.
  - Tunable constants and the default `ROBOT_BASE_ZONE`.
- Public API re-exported from the `cobot_safety` package root.
- Test suite covering enforcement behavior, geometry primitives, and edge
  cases, with a standalone runner that works without pytest.
- PEP 621 packaging metadata with src/ layout and Python 3.10–3.12 support.
- README with quickstart, API reference, and coordinate-system documentation.

### Fixed
- Corrected the `build-backend` in `pyproject.toml`
  (`setuptools.backends.legacy:build` → `setuptools.build_meta`), which had
  prevented `pip install -e .` from running.

[Unreleased]: https://github.com/srikeerthis/cobot-safety/compare/v0.1.0...HEAD
[0.1.0]: https://github.com/srikeerthis/cobot-safety/releases/tag/v0.1.0
