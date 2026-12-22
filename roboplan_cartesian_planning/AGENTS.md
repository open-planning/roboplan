# roboplan_cartesian_planning

- Depends on `roboplan_core`, `roboplan_oink` and `roboplan_toppra`; do not add a dependency on
  `roboplan_simple_ik`.
- Build the `Oink` solver and TOPP-RA parameterizer once in the planner constructor and reuse them across
  `plan()` calls; never rebuild them per call.
- Call `CartesianPlannerOptions::validate()` before using options.
- The start configuration must be a full model configuration (size `nq`) at or near the first waypoint;
  the initial IK only closes small gaps and is not a substitute for good seeding.
- Extend the existing retry loops in `cartesian_path_planner.cpp` rather than adding new retry layers.
