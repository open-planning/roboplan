---
name: verify-change
description: Build, test, lint and clang-tidy a RoboPlan change before calling it done. Use after editing C++, Python bindings, CMake or tests in any roboplan package.
---

# Verify a RoboPlan change

A change is done when every touched package builds, its C++ and Python tests pass, and lint and
clang-tidy are clean.

- Commands: the Pixi section of `docs/source/getting_started/installation.rst` (build, `test`,
  `test_py`, `lint`, `clang-tidy`, each scoped to `PACKAGE_NAME` where supported).
- If you changed bindings, regenerate and commit the stubs as described under "Creating Python
  Bindings" in `docs/source/getting_started/contributor_guide.rst`.
- Testing rules: "Coding Conventions" in the same guide.
