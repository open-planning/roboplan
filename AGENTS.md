# RoboPlan

C++20 robot motion planning library on Pinocchio: CMake packages with nanobind Python bindings,
built and tested through Pixi.

## Layout
- `roboplan_core` — core library (`Scene`, `JointConfiguration`, `JointTrajectory`, paths, collision). Namespace `roboplan`, target `roboplan::roboplan`.
- `roboplan_common` (CMake/Python helpers), `roboplan_example_models` (URDF/mesh test fixtures).
- Algorithms, mostly depending only on core (see nested `AGENTS.md`): `roboplan_simple_ik`, `roboplan_oink` (QP-based IK), `roboplan_rrt`, `roboplan_toppra`, `roboplan_cartesian_planning`.
- `roboplan_examples`, `docs/`, `benchmarks/`, `superbuild/` (single CMake entry point); `roboplan/` is a pure-Python metapackage.
- Per package: `bindings/` (Python), `test/`, and a nested `AGENTS.md` where it has non-obvious rules.

## Commands (repo root)
- `pixi run build [package]`, `pixi run build_asan [package]`
- `pixi run test [package]` (C++), `pixi run test_py` (bindings), `pixi run test_all`
- `pixi run --environment lint lint` (pre-commit: clang-format, ruff, codespell, cmake-format)
- `pixi run clang-tidy [package]`; formatting and naming are enforced by lint and clang-tidy.
- After binding changes, run `pixi run -e ci install` (per the contributor guide, this keeps the generated Python stubs in sync; CI checks them).

## Rules
1. Implement in C++ and expose Python bindings; bindings mirror C++ names 1:1 (camelCase), return by
   value, and convert `tl::expected` with `unwrap_expected()`. Test both the C++ and Python side (`<package>/bindings/test/`; add it if missing).
2. Reuse core C++ types (`Scene`, `JointConfiguration`, ...) and `roboplan_example_models`; never define a
   parallel type. No plugin/abstract-interface layers and no ROS or other middleware in these packages.
3. `nq` for configurations, `nv` for velocities/accelerations/Jacobians; never assume they match.
   SI units, radians.
4. Recoverable failures return `tl::expected<T, std::string>`; exceptions only for constructor/setup
   invariant violations. Fail loudly: never return placeholder data or silently skip a step.
5. Ask before adding any third-party dependency (FetchContent, `find_package`, vendored), and ask
   when a requirement, name, or signature is underspecified.
6. Keep changes minimal; remove code your change leaves unused.
7. Done means the touched packages build and their tests pass. Never weaken a tolerance or
   assertion to get green. Test error paths and boundaries.
8. Verify third-party APIs (Pinocchio, proxsuite, Eigen) against the installed headers; do not guess
   signatures.

## Git and PRs
- PRs are squash-merged and the title becomes the changelog entry: short, imperative ("Add ...").
- Don't edit `CHANGELOG.rst`; it is generated at release.
- Don't draft PR or issue comments unless asked; the user must be able to explain every line.
- Contribution guide: `docs/source/getting_started/contributor_guide.rst`.
