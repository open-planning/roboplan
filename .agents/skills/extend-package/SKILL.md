---
name: extend-package
description: Design rules for adding features, options, planners, solvers or dependencies to RoboPlan C++ packages. Use before changing public headers or adding a class, option, mode or dependency in any roboplan_* package.
---

# Extend a RoboPlan package

Read before designing the change:

1. `docs/source/design/philosophy.rst`: standard types, options over new classes, no plugins or
   middleware.
2. `docs/source/getting_started/contributor_guide.rst`: "Coding Conventions" and the "Package Notes"
   entry for the package you are changing.
3. The package's page under `docs/source/concepts/` and its public headers.

Ask the user before adding a third-party dependency. Finish with the `verify-change` skill.
