# roboplan_rrt

- Depends only on `roboplan_core`. The KD-tree is nanoflann (system copy >= 2.0.1, else fetched),
  linked privately, so it must not appear in public headers.
- RRT-Connect (`rrt_connect`), RRT* (`rrt_star`) and `fast_return` are independent, combinable
  options on the single `RRT` class (`RRTOptions` in `rrt.hpp`); add variants as options, not new
  planner classes.
- Bindings: `bindings/src/rrt.cpp`, tests in `bindings/test/test_rrt.py`.
