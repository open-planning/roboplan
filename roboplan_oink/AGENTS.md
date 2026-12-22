# roboplan_oink

- Depends only on `roboplan_core`. proxsuite must never leak into public headers or the export interface.
- Enable the ProxQP warm start only after a successful solve.
- `Oink` and each barrier own their own `pinocchio::Data`; never reuse the `Scene`'s.
- The collision context is a snapshot: call `Oink::refreshContext()` after changing scene collision
  geometry (not thread-safe against a running solve).
- Every new task, constraint or barrier needs Python bindings and a registered test.
