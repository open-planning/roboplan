---
name: python-bindings
description: Add or change nanobind Python bindings in a RoboPlan package, including stubs and Python tests. Use when editing any `<package>/bindings/` directory or exposing a new C++ class, function or option to Python.
---

# Python bindings

Follow "Creating Python Bindings" in `docs/source/getting_started/contributor_guide.rst`: naming,
`unwrap_expected()`, GIL release, stubs, and where Python tests go and how to register them.

`pixi run lint` enforces the naming, stub and test-registration rules; its messages name the file to
fix. Finish with the `verify-change` skill.
