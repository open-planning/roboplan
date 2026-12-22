# roboplan-ruckig

Ruckig jerk-limited online and offline trajectory generation wrapper for RoboPlan.

Supports revolute, prismatic, continuous, and planar joints (with planar velocities and accelerations converted between Pinocchio's body frame and collapsed world `(x, y, theta)` coordinates). Mimic joints are skipped and floating joints are not supported.

See `roboplan_examples/python/example_action_chunk_tracking.py --use-ruckig` and `roboplan_examples/python/example_teleop.py --use-ruckig` for OInK + Ruckig smoothing examples.
