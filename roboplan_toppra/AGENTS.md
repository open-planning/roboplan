# roboplan_toppra

- Upstream TOPP-RA types appear in the public `toppra.hpp`, so they are part of the public interface.
- Spline fitting modes are options on the single `PathParameterizerTOPPRA` class; Cubic, Adaptive and
  LinearBlend collision check and fall back to Hermite. Add modes there, not as new classes.
- Validate every new option like the existing ones (positive `dt`, scales in `(0, 1]`).
- Add Python tests under `bindings/test/` when you change the bindings.
