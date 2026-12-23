# RoboPlan

C++20 robot motion planning library on Pinocchio: CMake packages with nanobind Python bindings.
Pixi is recommended for development (ROS and plain CMake also work).

## Where to look
- Packages: `README.md`.
- Build, test, lint and clang-tidy commands (Pixi): `docs/source/getting_started/installation.rst`.
- Design principles: `docs/source/design/philosophy.rst`.
- Bindings, stubs, conventions (`nq`/`nv`, `tl::expected`, dependencies), PRs: `docs/source/getting_started/contributor_guide.rst`.
- Task procedures live in `.agents/skills/`; read the matching `SKILL.md` before extending a package,
  changing bindings, or finishing a change.

## Rules
1. Ask when a requirement, name, or signature is underspecified.
2. Ask before adding a third-party dependency.
3. Keep changes minimal; remove code your change leaves unused.
4. Don't draft PR or issue comments unless asked; the user must be able to explain every line.
