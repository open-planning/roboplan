# roboplan_toppra

- Depends on `roboplan_core` and upstream TOPP-RA (`find_package(toppra)`, else fetched, pinned in
  `CMakeLists.txt`). Its types appear in `toppra.hpp`, so they are part of the public interface.
- Spline fitting modes (`SplineFittingMode`: Hermite, Cubic, Adaptive, LinearBlend) are options on the
  single `PathParameterizerTOPPRA` class; Cubic, Adaptive and LinearBlend collision check and fall
  back to Hermite. Add modes there, not as new classes.
- Options are validated (positive `dt`, scales in `(0, 1]`); keep new options validated the same way.
- Bindings: `bindings/src/toppra.cpp`. Tests are C++ only (`test/test_toppra.cpp`); add Python tests
  under `bindings/test/` when you change the bindings.
