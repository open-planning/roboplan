# roboplan_rrt

- Depends only on `roboplan_core`; the KD-tree library must not appear in public headers.
- RRT-Connect, RRT* and `fast_return` are combinable options on the single `RRT` class. Add variants as
  options, not new planner classes.
