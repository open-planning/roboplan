# RoboPlan

C++20 robot motion planning library on Pinocchio: CMake packages with nanobind Python bindings.
Pixi is recommended for development (ROS and plain CMake also work).
Some packages have a nested `AGENTS.md` with local rules.

## Where to look
- Packages: `README.md`.
- Build, test, lint commands: `docs/source/getting_started/installation.rst`, section "From Source" -> "Pixi (Recommended)". Pixi tasks need `-e default` (bare `pixi run build` is ambiguous), except lint.
- Design principles: `docs/source/design/philosophy.rst`.
- Bindings, stubs, conventions (`nq`/`nv`, `tl::expected`, dependencies), PRs: `docs/source/getting_started/contributor_guide.rst`.

## Rules
1. Follow the design philosophy: reuse the standard core types (never a parallel type), no
   plugin/abstract-interface layers, no middleware. Bindings mirror C++ names 1:1 (camelCase), return by
   value and convert `tl::expected` with `unwrap_expected()`. Test both C++ and Python
   (`<package>/bindings/test/`; add it if missing). Use `roboplan_example_models` for test fixtures.
2. Follow the coding conventions in the contributor guide. Ask before adding a third-party dependency.
3. Ask when a requirement, name, or signature is underspecified.
4. Keep changes minimal; remove code your change leaves unused.
5. Done means the touched packages build and their tests pass; run lint before finishing.
6. Verify third-party APIs (Pinocchio, proxsuite, Eigen) against the installed headers; do not guess
   signatures.
7. Don't draft PR or issue comments unless asked; the user must be able to explain every line.
