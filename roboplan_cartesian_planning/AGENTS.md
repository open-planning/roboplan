# roboplan_cartesian_planning

- Depends on `roboplan_core`, `roboplan_oink` (differential-IK tracking) and `roboplan_toppra`
  (time parameterization); not on `roboplan_simple_ik`.
- The `Oink` solver and TOPP-RA parameterizer are built once in the planner constructor and reused
  across `plan()` calls; never rebuild them per call.
- Call `CartesianPlannerOptions::validate()` before using options; it returns a `tl::expected`.
- The start configuration must be a full model configuration (size `nq`) at or near the first
  waypoint; the planner's initial IK convergence only closes small gaps and is not a substitute for good seeding.
- Extend the existing retry loops in `cartesian_path_planner.cpp` rather than adding new retry layers.
