# RoboPlan

C++20 robot motion planning library built on Pinocchio, organized as a meta-package of
interdependent CMake packages with nanobind Python bindings, built and tested through Pixi.
Pre-1.0: breaking changes are expected.

## Layout
- `roboplan_core` — core library (`Scene`, `JointConfiguration`, `JointTrajectory`, paths, collision). C++ namespace `roboplan`, CMake target `roboplan::roboplan`.
- `roboplan_common` — shared CMake macros and Python install helpers.
- `roboplan_example_models` — URDF/mesh fixtures for tests and examples.
- `roboplan_simple_ik`, `roboplan_oink` (QP-based IK), `roboplan_rrt`, `roboplan_toppra`, `roboplan_cartesian_planning` — algorithm packages, each depending on `roboplan_core`.
- `roboplan_examples` — C++ and Python examples. `roboplan/` is a pure-Python metapackage.
- `superbuild/` — single CMake entry point used by Pixi, plain CMake and wheel builds.
- Each package keeps Python bindings in `<package>/bindings/` and tests in `<package>/test/`.

## Commands (run from the repo root)
- Build: `pixi run build [package]` (all packages if omitted); `pixi run build_asan [package]` for ASan.
- Test: `pixi run test [package]` (C++), `pixi run test_py` (Python bindings), `pixi run test_all`.
- Lint: `pixi run --environment lint lint`. Static analysis: `pixi run clang-tidy [package]`.
- Formatting is owned by clang-format/pre-commit; do not hand-format or argue with it.

## Rules
1. Reuse core types (`Scene`, `JointConfiguration`, `JointTrajectory`, `roboplan_example_models`
   fixtures); never define a parallel type for something core already models.
2. Do not add a third-party dependency (FetchContent, `find_package`, vendored source) without
   explicit user approval.
3. If a requirement, name, signature or design trade-off is underspecified, ask instead of assuming.
4. Configurations use `nq`, velocities/accelerations/Jacobians use `nv`; never assume `nq == nv`.
   SI units, angles in radians.
5. Recoverable per-call failures return `tl::expected<T, std::string>`; exceptions are for
   constructor/setup invariant violations.
6. Python bindings mirror C++ names 1:1 (camelCase), return by value, and convert
   `tl::expected` with `unwrap_expected()`. Add tests on both the C++ and Python side.
7. Never weaken an existing test tolerance or assertion to make a test pass; stop and explain.
   Seeded planner/solver tests must be deterministic.

Contribution details: `docs/source/getting_started/contributor_guide.rst`.
Package-specific notes live in each package's `AGENTS.md`.
