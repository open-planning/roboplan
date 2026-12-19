# roboplan_oink

- Depends only on `roboplan_core`. proxsuite is used via `find_package`, otherwise fetched with
  FetchContent (pinned in `CMakeLists.txt`), and linked `PRIVATE` and confined to `src/qp_backend.cpp`; never let it
  leak into public headers or the export interface.
- ProxQP warm start (`WARM_START_WITH_PREVIOUS_RESULT`) may only be enabled after a successful
  solve; keep that ordering in `qp_backend.cpp`.
- `Oink` and each barrier own their own pre-allocated `pinocchio::Data`; never reuse the `Scene`'s.
- The collision context is snapshotted from the scene at construction; call
  `Oink::refreshContext()` after changing scene collision geometry (not thread-safe vs. a running solve).
- New tasks, constraints and barriers follow the existing one-header-plus-source-per-type layout
  under `include/roboplan_oink/{tasks,constraints,barriers}/` and `src/`; also expose it in
  `bindings/src/optimal_ik.cpp`, and register every new test file in `test/CMakeLists.txt`.
