from collections.abc import Callable, Sequence
from typing import Annotated, overload

import numpy
from numpy.typing import NDArray
import roboplan.core._core_ext


class Task:
    """Abstract base class for IK tasks."""

    @property
    def gain(self) -> float:
        """Task gain for low-pass filtering."""

    @property
    def weight(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None, None), order='F')]:
        """Weight matrix for cost normalization."""

    @property
    def lm_damping(self) -> float:
        """Levenberg-Marquardt damping."""

    @property
    def priority(self) -> int:
        """
        Priority level (1 = highest; lower priorities are projected into the nullspace of higher priorities).
        """

    @property
    def num_variables(self) -> int:
        """Number of optimization variables."""

    @property
    def singularity_threshold(self) -> float:
        """
        Singular values of the weighted Jacobian below this are damped (0 = off).
        """

    @singularity_threshold.setter
    def singularity_threshold(self, arg: float, /) -> None: ...

class FrameTaskOptions:
    """Parameters for FrameTask."""

    def __init__(self, position_cost: float = 1.0, orientation_cost: float = 1.0, task_gain: float = 1.0, lm_damping: float = 0.0, position_saturation: float = float('inf'), orientation_saturation: float = float('inf'), position_tolerance: float = 0.001, orientation_tolerance: float = 0.001, priority: int = 1, singularity_threshold: float = 0.0) -> None:
        """Constructor with custom parameters."""

    @property
    def position_cost(self) -> float:
        """Position cost weight."""

    @position_cost.setter
    def position_cost(self, arg: float, /) -> None: ...

    @property
    def orientation_cost(self) -> float:
        """Orientation cost weight."""

    @orientation_cost.setter
    def orientation_cost(self, arg: float, /) -> None: ...

    @property
    def task_gain(self) -> float:
        """Task gain for low-pass filtering."""

    @task_gain.setter
    def task_gain(self, arg: float, /) -> None: ...

    @property
    def lm_damping(self) -> float:
        """Levenberg-Marquardt damping."""

    @lm_damping.setter
    def lm_damping(self, arg: float, /) -> None: ...

    @property
    def position_saturation(self) -> float:
        """Per-step cap on the position error norm (meters). Infinite = no cap."""

    @position_saturation.setter
    def position_saturation(self, arg: float, /) -> None: ...

    @property
    def orientation_saturation(self) -> float:
        """
        Per-step cap on the orientation error norm (radians). Infinite = no cap.
        """

    @orientation_saturation.setter
    def orientation_saturation(self, arg: float, /) -> None: ...

    @property
    def position_tolerance(self) -> float:
        """
        Position error norm (meters) within which solveIterativeIk() treats the task as reached.
        """

    @position_tolerance.setter
    def position_tolerance(self, arg: float, /) -> None: ...

    @property
    def orientation_tolerance(self) -> float:
        """
        Orientation error norm (radians) within which solveIterativeIk() treats the task as reached.
        """

    @orientation_tolerance.setter
    def orientation_tolerance(self, arg: float, /) -> None: ...

    @property
    def priority(self) -> int:
        """
        Priority level (1 = highest). Tasks at higher priority numbers are projected into the nullspace of lower priority numbers. Must be >= 1.
        """

    @priority.setter
    def priority(self, arg: int, /) -> None: ...

    @property
    def singularity_threshold(self) -> float:
        """
        Singular values of the weighted Jacobian W*J below this are damped, which bounds the step in near-singular directions. Lower priority levels may use the damped directions at a soft cost. 0 disables.
        """

    @singularity_threshold.setter
    def singularity_threshold(self, arg: float, /) -> None: ...

class FrameTask(Task):
    """Task to reach a target pose for a specified frame."""

    def __init__(self, oink: Oink, scene: roboplan.core._core_ext.Scene, target_pose: roboplan.core._core_ext.CartesianConfiguration, options: FrameTaskOptions = ...) -> None: ...

    @property
    def frame_name(self) -> str:
        """Name of the frame to control."""

    @property
    def frame_id(self) -> int:
        """Index of the frame in the scene's Pinocchio model."""

    @property
    def v_indices(self) -> Annotated[NDArray[numpy.int32], dict(shape=(None,), order='C')]:
        """Velocity vector indices for the joint group."""

    @property
    def target_pose(self) -> roboplan.core._core_ext.CartesianConfiguration:
        """Target pose for the frame."""

    @property
    def position_saturation(self) -> float:
        """Per-step cap on the position error norm (meters)."""

    @property
    def orientation_saturation(self) -> float:
        """Per-step cap on the orientation error norm (radians)."""

    def setTargetFrameTransform(self, tform: Annotated[NDArray[numpy.float64], dict(shape=(4, 4), order='F')]) -> None:
        """Sets the target transform for this frame task."""

class ConfigurationTaskOptions:
    """Parameters for ConfigurationTask."""

    def __init__(self, task_gain: float = 1.0, lm_damping: float = 0.0, tolerance: float = 0.001, priority: int = 1, retarget_each_attempt: bool = False) -> None: ...

    @property
    def task_gain(self) -> float:
        """Task gain for low-pass filtering."""

    @task_gain.setter
    def task_gain(self, arg: float, /) -> None: ...

    @property
    def lm_damping(self) -> float:
        """Levenberg-Marquardt damping."""

    @lm_damping.setter
    def lm_damping(self, arg: float, /) -> None: ...

    @property
    def tolerance(self) -> float:
        """
        Joint error norm (radians) within which solveIterativeIk() treats the task as reached.
        """

    @tolerance.setter
    def tolerance(self, arg: float, /) -> None: ...

    @property
    def priority(self) -> int:
        """
        Priority level (1 = highest). Tasks at higher priority numbers are projected into the nullspace of lower priority numbers. Must be >= 1.
        """

    @priority.setter
    def priority(self, arg: int, /) -> None: ...

    @property
    def retarget_each_attempt(self) -> bool:
        """
        Whether solveIterativeIk() sets the target to the configuration each attempt starts from, replacing the current one.
        """

    @retarget_each_attempt.setter
    def retarget_each_attempt(self, arg: bool, /) -> None: ...

class ConfigurationTask(Task):
    """Task to reach a target joint configuration."""

    def __init__(self, oink: Oink, target_q: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')], joint_weights: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')], options: ConfigurationTaskOptions = ...) -> None: ...

    @property
    def target_q(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Target joint configuration."""

    @target_q.setter
    def target_q(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')], /) -> None: ...

    @property
    def joint_weights(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Weights for each joint in the configuration task."""

    @joint_weights.setter
    def joint_weights(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')], /) -> None: ...

    @property
    def retarget_each_attempt(self) -> bool:
        """
        Whether solveIterativeIk() sets the target to the configuration each attempt starts from.
        """

    @retarget_each_attempt.setter
    def retarget_each_attempt(self, arg: bool, /) -> None: ...

    def setTargetConfiguration(self, target: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]) -> None:
        """
        Sets the target joint configuration for this task, for runtime retargeting.
        """

class CenterOfMassTaskOptions:
    """Parameters for CenterOfMassTask."""

    def __init__(self, cost: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] = ..., task_gain: float = 1.0, lm_damping: float = 0.0, tolerance: float = 0.001, priority: int = 1) -> None: ...

    @property
    def cost(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """Cost weight per world axis. Zero leaves an axis free."""

    @cost.setter
    def cost(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')], /) -> None: ...

    @property
    def task_gain(self) -> float:
        """Task gain for low-pass filtering."""

    @task_gain.setter
    def task_gain(self, arg: float, /) -> None: ...

    @property
    def lm_damping(self) -> float:
        """Levenberg-Marquardt damping."""

    @lm_damping.setter
    def lm_damping(self, arg: float, /) -> None: ...

    @property
    def tolerance(self) -> float:
        """
        Error norm (meters) within which solveIterativeIk() treats the task as reached.
        """

    @tolerance.setter
    def tolerance(self, arg: float, /) -> None: ...

    @property
    def priority(self) -> int:
        """Priority level (1 = highest)."""

    @priority.setter
    def priority(self, arg: int, /) -> None: ...

class CenterOfMassTask(Task):
    """Task to reach a world-frame center of mass position."""

    def __init__(self, oink: Oink, target: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')], options: CenterOfMassTaskOptions = ...) -> None: ...

    @property
    def target(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """Target center of mass position."""

    @target.setter
    def target(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')], /) -> None: ...

class Constraints:
    """Abstract base class for IK constraints."""

class PositionLimit(Constraints):
    """Constraint to enforce joint position limits."""

    def __init__(self, oink: Oink, gain: float = 1.0, joint_lower_limits: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] = ..., joint_upper_limits: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] = ..., max_pullback: float = 0.0) -> None:
        """
        Create a position limit constraint.

        Args:
            oink: The Oink solver this constraint will be used with.
            gain: Scaling factor for how aggressively to steer away from limits.
            joint_lower_limits: Lower limits in group joint order (size num_variables).
                If empty, the scene model's joint limits are used.
            joint_upper_limits: Upper limits in group joint order (size num_variables).
                If empty, the scene model's joint limits are used.
            max_pullback: Maximum amount per step a joint outside the limits is pulled
                back inside them (scaled by gain). 0 keeps joints outside the limits
                from moving further out, without pulling them back. solveIterativeIk()
                only accepts solutions within the limits, so set this above 0 whenever
                the start, or a random restart, may be outside them.
        """

    @property
    def config_limit_gain(self) -> float:
        """Gain for position limit enforcement."""

    @config_limit_gain.setter
    def config_limit_gain(self, arg: float, /) -> None: ...

    @property
    def max_pullback(self) -> float:
        """Maximum per-step pullback for joints outside the limits."""

    @max_pullback.setter
    def max_pullback(self, arg: float, /) -> None: ...

class VelocityLimit(Constraints):
    """Constraint to enforce joint velocity limits."""

    def __init__(self, oink: Oink, dt: float, v_max: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]) -> None: ...

    @property
    def dt(self) -> float:
        """Time step for velocity calculation."""

    @dt.setter
    def dt(self, arg: float, /) -> None: ...

    @property
    def v_max(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Maximum joint velocities."""

    @v_max.setter
    def v_max(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')], /) -> None: ...

class AccelerationLimit(Constraints):
    """
    Constraint to enforce joint acceleration limits by bounding the change in velocity
    between successive IK steps (plus a braking-distance term toward position limits, and
    optionally one toward the task target).
    Inspired by pink.limits.AccelerationLimit.
    """

    def __init__(self, oink: Oink, dt: float, a_max: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]) -> None:
        """Create an acceleration limit with per-joint maximum accelerations."""

    def setLastVelocity(self, v_prev: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]) -> None:
        """
        Record the velocity integrated on the previous step (delta_q_prev = v_prev * dt,
        reusing the constraint's dt). Call once per control step before solving so the
        acceleration bound is centered on the previous velocity.
        """

    def setTargetDisplacement(self, delta_q_target: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]) -> None:
        """
        Enable the braking-distance bound toward the task target for the next solve.

        Pass the remaining joint displacement to the target, i.e., the step that would zero
        the task errors outright.
        Call once per control step, before solving.
        """

    def clearTargetDisplacement(self) -> None:
        """Drop the target displacement, disabling the target braking bound."""

    def reset(self) -> None:
        """
        Reset the previous-step displacement to zero and drop the target displacement
        (e.g. when the robot is at rest).
        """

    @property
    def dt(self) -> float:
        """Time step for acceleration calculation."""

    @dt.setter
    def dt(self, arg: float, /) -> None: ...

    @property
    def a_max(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Maximum joint accelerations."""

    @a_max.setter
    def a_max(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')], /) -> None: ...

    @property
    def delta_q_prev(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """Displacement applied on the previous step."""

    @delta_q_prev.setter
    def delta_q_prev(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')], /) -> None: ...

    @property
    def delta_q_target(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | None:
        """
        Remaining displacement to the task target, or None to disable target braking.
        """

    @delta_q_target.setter
    def delta_q_target(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | None, /) -> None: ...

class RelativePoseConstraint(Constraints):
    """
    Constraint that keeps the pose of frame_b relative to frame_a within a per-axis
    position/orientation tolerance of target_pose (tolerances are in the target frame).
    """

    def __init__(self, oink: Oink, scene: roboplan.core._core_ext.Scene, frame_a: str, frame_b: str, target_pose: Annotated[NDArray[numpy.float64], dict(shape=(4, 4), order='F')], gain: float = 1.0, position_tolerance: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] = ..., orientation_tolerance: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')] = ...) -> None:
        """
        Create a relative pose constraint.

        Args:
            oink: The Oink solver this constraint will be used with.
            scene: The scene used to resolve the frame IDs.
            frame_a: Name of the reference frame.
            frame_b: Name of the constrained frame.
            target_pose: Target pose of frame_b in frame_a (4x4).
            gain: Fraction of the excess error to remove per step (0 < gain <= 1).
            position_tolerance: Per-axis position tolerance (meters), in the target frame.
            orientation_tolerance: Per-axis orientation tolerance (radians), in the target
                frame. Use an infinite tolerance to leave an axis free.
        """

    @property
    def frame_a(self) -> str:
        """Reference frame name."""

    @property
    def frame_b(self) -> str:
        """Constrained frame name."""

    @property
    def target_pose(self) -> Annotated[NDArray[numpy.float64], dict(shape=(4, 4), order='F')]:
        """Target pose of frame_b in frame_a (4x4)."""

    @target_pose.setter
    def target_pose(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(4, 4), order='F')], /) -> None: ...

    @property
    def gain(self) -> float:
        """Fraction of the excess error to remove per step (0 < gain <= 1)."""

    @gain.setter
    def gain(self, arg: float, /) -> None: ...

    @property
    def position_tolerance(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """Per-axis position tolerance (meters)."""

    @position_tolerance.setter
    def position_tolerance(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')], /) -> None: ...

    @property
    def orientation_tolerance(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """Per-axis orientation tolerance (radians)."""

    @orientation_tolerance.setter
    def orientation_tolerance(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')], /) -> None: ...

class SupportPolygonConstraint(Constraints):
    """
    Constraint that keeps the center of mass over a support polygon on flat ground.
    """

    def __init__(self, oink: Oink, contact_points: Annotated[NDArray[numpy.float64], dict(shape=(None, 2), order='F')], margin: float = 0.0, gain: float = 1.0) -> None:
        """
        Create a support polygon constraint.

        Args:
            oink: The Oink solver this constraint will be used with.
            contact_points: World-frame xy positions of the contact points, one per row.
            margin: Distance (meters) to shrink the polygon inward by.
            gain: Fraction of the excess to remove per step (0 < gain <= 1).
        """

class Barrier:
    """Abstract base class for Control Barrier Functions."""

    def getNumBarriers(self, context: roboplan.core._core_ext.SceneContext) -> int:
        """Get the number of barrier constraints."""

    @property
    def gain(self) -> float:
        """Barrier gain (gamma)."""

    @property
    def barrier_values(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """h(q) values from the last evaluation."""

    @property
    def dt(self) -> float:
        """Timestep."""

    @property
    def safe_displacement_gain(self) -> float:
        """Gain for safe displacement regularization."""

    @property
    def safety_margin(self) -> float:
        """Conservative margin for hard constraints."""

class ConstraintAxisSelection:
    """Axis selection for position barrier constraints."""

    def __init__(self, x: bool = True, y: bool = True, z: bool = True) -> None:
        """Constructor with axis enable flags."""

    @property
    def x(self) -> bool:
        """Constrain X axis."""

    @x.setter
    def x(self, arg: bool, /) -> None: ...

    @property
    def y(self) -> bool:
        """Constrain Y axis."""

    @y.setter
    def y(self, arg: bool, /) -> None: ...

    @property
    def z(self) -> bool:
        """Constrain Z axis."""

    @z.setter
    def z(self, arg: bool, /) -> None: ...

class PositionBarrier(Barrier):
    """
    Position barrier constraint that keeps a frame within an axis-aligned bounding box.
    """

    def __init__(self, oink: Oink, scene: roboplan.core._core_ext.Scene, frame_name: str, p_min: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')], p_max: Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')], dt: float, axis_selection: ConstraintAxisSelection = ..., gain: float = 1.0, safe_displacement_gain: float = 1.0, safety_margin: float = 0.0) -> None:
        """Create a position barrier with optional axis selection."""

    def getFramePosition(self, context: roboplan.core._core_ext.SceneContext) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """Get the current frame position in world coordinates."""

    @property
    def frame_name(self) -> str:
        """Name of the constrained frame."""

    @property
    def axis_selection(self) -> ConstraintAxisSelection:
        """Axis selection for constraints."""

    @property
    def p_min(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """Minimum position bounds."""

    @property
    def p_max(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """Maximum position bounds."""

class SelfCollisionBarrierOptions:
    """Parameters for SelfCollisionBarrier."""

    def __init__(self, n_collision_pairs: int = 1, gain: float = 1.0, safe_displacement_gain: float = 1.0, d_min: float = 0.02, safety_margin: float = 0.0, d_max: float | None = 0.25) -> None:
        """Constructor with custom parameters."""

    @property
    def n_collision_pairs(self) -> int:
        """
        Maximum number of closest collision pairs to constrain. Must be > 0; values above the scene's pair count are clipped.
        """

    @n_collision_pairs.setter
    def n_collision_pairs(self, arg: int, /) -> None: ...

    @property
    def gain(self) -> float:
        """Barrier gain (gamma)."""

    @gain.setter
    def gain(self, arg: float, /) -> None: ...

    @property
    def safe_displacement_gain(self) -> float:
        """Gain for safe displacement regularization."""

    @safe_displacement_gain.setter
    def safe_displacement_gain(self, arg: float, /) -> None: ...

    @property
    def d_min(self) -> float:
        """
        Minimum allowed distance between any pair of bodies. Must be non-negative.
        """

    @d_min.setter
    def d_min(self, arg: float, /) -> None: ...

    @property
    def safety_margin(self) -> float:
        """Conservative margin for hard constraint guarantee."""

    @safety_margin.setter
    def safety_margin(self, arg: float, /) -> None: ...

    @property
    def d_max(self) -> float | None:
        """
        Maximum distance (meters) at which a collision pair is tracked; pairs whose bounding boxes are farther apart than this skip exact narrow-phase distance. Visibility / performance bound, not a separation limit. None disables culling.
        """

    @d_max.setter
    def d_max(self, arg: float | None, /) -> None: ...

class SelfCollisionBarrier(Barrier):
    """
    Self-collision avoidance barrier based on coal collision pair distances.

    Constrains the closest `n_collision_pairs` collision pairs in the scene to remain at
    least `d_min` apart. Inspired by pink.barriers.SelfCollisionBarrier.
    """

    def __init__(self, oink: Oink, scene: roboplan.core._core_ext.Scene, dt: float, options: SelfCollisionBarrierOptions = ...) -> None:
        """Create a self-collision barrier."""

    @property
    def n_collision_pairs(self) -> int:
        """
        Number of closest collision pairs constrained (clipped to the scene's pair count).
        """

    @property
    def d_min(self) -> float:
        """Minimum allowed distance between any pair of bodies."""

    @property
    def d_max(self) -> float | None:
        """
        Maximum distance (meters) at which a collision pair is tracked; pairs whose bounding boxes are farther apart than this skip exact narrow-phase distance. None disables culling.
        """

    @property
    def closest_pair_indices(self) -> list[int]:
        """Collision pair indices constrained in the last evaluation."""

class OinkSettings:
    """Solver settings for the Oink QP (ProxQP)."""

    def __init__(self) -> None: ...

    @property
    def eps_abs(self) -> float:
        """Absolute stopping tolerance on the primal/dual residuals."""

    @eps_abs.setter
    def eps_abs(self, arg: float, /) -> None: ...

    @property
    def eps_rel(self) -> float:
        """
        Relative stopping tolerance on the primal/dual residuals (0 disables it).
        """

    @eps_rel.setter
    def eps_rel(self, arg: float, /) -> None: ...

    @property
    def max_iter(self) -> int:
        """Maximum number of solver iterations."""

    @max_iter.setter
    def max_iter(self, arg: int, /) -> None: ...

    @property
    def verbose(self) -> bool:
        """Print solver internals to stdout."""

    @verbose.setter
    def verbose(self, arg: bool, /) -> None: ...

    @property
    def warm_start(self) -> bool:
        """
        Warm start each solve with the previous solution (recommended for control loops).
        """

    @warm_start.setter
    def warm_start(self, arg: bool, /) -> None: ...

    @property
    def primal_infeasibility_solving(self) -> bool:
        """
        When the QP is primal-infeasible, solve the closest feasible problem in the
        least-squares sense instead of failing, so solveIk() always returns a usable
        displacement.
        """

    @primal_infeasibility_solving.setter
    def primal_infeasibility_solving(self, arg: bool, /) -> None: ...

class IterativeSolveOptions:
    """Options for Oink.solveIterativeIk()."""

    def __init__(self) -> None: ...

    @property
    def max_iters(self) -> int:
        """Max iterations for one try of the solver."""

    @max_iters.setter
    def max_iters(self, arg: int, /) -> None: ...

    @property
    def max_time(self) -> float:
        """Max total computation time, in seconds."""

    @max_time.setter
    def max_time(self, arg: float, /) -> None: ...

    @property
    def max_restarts(self) -> int:
        """Maximum number of random restarts until success."""

    @max_restarts.setter
    def max_restarts(self, arg: int, /) -> None: ...

    @property
    def stagnation_improvement(self) -> float:
        """
        An iteration counts as stagnant unless it shrinks the error to below this fraction of the best so far.
        """

    @stagnation_improvement.setter
    def stagnation_improvement(self, arg: float, /) -> None: ...

    @property
    def max_stagnant_iters(self) -> int:
        """
        Consecutive stagnant iterations after which an attempt gives up and restarts.
        """

    @max_stagnant_iters.setter
    def max_stagnant_iters(self, arg: int, /) -> None: ...

    @property
    def max_constraint_violation_norm(self) -> float:
        """The maximum norm of any constraint violation at the solution."""

    @max_constraint_violation_norm.setter
    def max_constraint_violation_norm(self, arg: float, /) -> None: ...

    @property
    def regularization(self) -> float:
        """Tikhonov regularization weight passed to each solveIk() step."""

    @regularization.setter
    def regularization(self, arg: float, /) -> None: ...

    @property
    def check_collisions(self) -> bool:
        """
        Whether to also require the solution to be collision-free over every collision pair.
        """

    @check_collisions.setter
    def check_collisions(self, arg: bool, /) -> None: ...

    @property
    def fast_return(self) -> bool:
        """
        If true, returns the first configuration within the tolerances; otherwise keeps iterating while the error still improves.
        """

    @fast_return.setter
    def fast_return(self, arg: bool, /) -> None: ...

    @property
    def restart_sampler(self) -> Callable[[Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')], roboplan.core._core_ext.SceneContext], Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | None]:
        """
        Function of (q_start, context) that samples the full configuration each restart starts from, or returns None to skip the restart. Draw from the context's RNG for Oink.setRngSeed() to apply, and do not keep the context after returning. If None, all the joints of the group are randomized.
        """

    @restart_sampler.setter
    def restart_sampler(self, sampler: Callable[[Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')], roboplan.core._core_ext.SceneContext], Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | None] | None) -> None: ...

class Oink:
    """Optimal Inverse Kinematics solver."""

    @overload
    def __init__(self, scene: roboplan.core._core_ext.Scene, group_name: str) -> None:
        """Constructor for a named joint group."""

    @overload
    def __init__(self, scene: roboplan.core._core_ext.Scene) -> None:
        """Constructor for the full robot (all joints)."""

    @overload
    def __init__(self, scene: roboplan.core._core_ext.Scene, group_name: str, settings: OinkSettings) -> None:
        """Constructor for a named joint group with custom solver settings."""

    @overload
    def __init__(self, scene: roboplan.core._core_ext.Scene, settings: OinkSettings) -> None:
        """Constructor for the full robot with custom solver settings."""

    @property
    def settings(self) -> OinkSettings:
        """
        QP solver settings. warm_start applies on every solve; the rest take effect when a priority level's solver is rebuilt (i.e., when its QP dimensions change).
        """

    @settings.setter
    def settings(self, arg: OinkSettings, /) -> None: ...

    @property
    def num_variables(self) -> int:
        """Number of optimization variables."""

    @property
    def joint_names(self) -> list[str]:
        """Names of the joints in the joint group."""

    @property
    def q_indices(self) -> Annotated[NDArray[numpy.int32], dict(shape=(None,), order='C')]:
        """Position indices of the joint group."""

    @property
    def v_indices(self) -> Annotated[NDArray[numpy.int32], dict(shape=(None,), order='C')]:
        """Velocity indices of the joint group."""

    @overload
    def solveIk(self, scene: roboplan.core._core_ext.Scene, tasks: Sequence[Task], constraints: Sequence[Constraints], barriers: Sequence[Barrier], delta_q: Annotated[NDArray[numpy.float64], dict(shape=(None,))], regularization: float = 1e-12) -> None:
        """
        Solve inverse kinematics for tasks, constraints, and barriers.

        Solves one QP per task priority level, highest first, each restricted to the
        nullspace of the levels above, minimizing weighted task errors subject to the
        constraints and barriers. Writes the result into delta_q.

        Args:
            tasks: List of weighted tasks to optimize for.
            constraints: List of constraints to satisfy.
            barriers: List of barrier functions for safety constraints.
            delta_q: Pre-allocated numpy array for output (size = num_variables).
                     Must be a contiguous float64 array. Modified in-place.
            regularization: Tikhonov regularization weight for the QP Hessian
                            (default: 1e-12). Higher values improve numerical stability
                            but may reduce task tracking accuracy.

        Raises:
            RuntimeError: If the QP solver fails to find a solution.

        Example:
            delta_q = np.zeros(oink.num_variables)
            oink.solveIk(scene, tasks, constraints, barriers, delta_q)
        """

    @overload
    def solveIk(self, scene: roboplan.core._core_ext.Scene, tasks: Sequence[Task], delta_q: Annotated[NDArray[numpy.float64], dict(shape=(None,))], regularization: float = 1e-12) -> None:
        """
        Solve inverse kinematics for tasks only (no constraints or barriers).

        Args:
            tasks: List of weighted tasks to optimize for.
            delta_q: Pre-allocated numpy array for output (size = num_variables).
            regularization: Tikhonov regularization weight (default: 1e-12).
        """

    @overload
    def solveIk(self, scene: roboplan.core._core_ext.Scene, tasks: Sequence[Task], constraints: Sequence[Constraints], delta_q: Annotated[NDArray[numpy.float64], dict(shape=(None,))], regularization: float = 1e-12) -> None:
        """
        Solve inverse kinematics for tasks with constraints (no barriers).

        Args:
            tasks: List of weighted tasks to optimize for.
            constraints: List of constraints to satisfy.
            delta_q: Pre-allocated numpy array for output (size = num_variables).
            regularization: Tikhonov regularization weight (default: 1e-12).
        """

    @overload
    def solveIk(self, scene: roboplan.core._core_ext.Scene, tasks: Sequence[Task], barriers: Sequence[Barrier], delta_q: Annotated[NDArray[numpy.float64], dict(shape=(None,))], regularization: float = 1e-12) -> None:
        """
        Solve inverse kinematics for tasks with barriers (no constraints).

        Args:
            tasks: List of weighted tasks to optimize for.
            barriers: List of barrier functions for safety constraints.
            delta_q: Pre-allocated numpy array for output (size = num_variables).
            regularization: Tikhonov regularization weight (default: 1e-12).
        """

    @overload
    def solveIk(self, q: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')], tasks: Sequence[Task], constraints: Sequence[Constraints], barriers: Sequence[Barrier], delta_q: Annotated[NDArray[numpy.float64], dict(shape=(None,))], regularization: float = 1e-12) -> None:
        """
        Solve inverse kinematics at an explicitly supplied configuration.

        The primary entry point; the scene overloads call this with the scene's current
        joint positions. Prefer it when several solvers run at once, since q never goes
        through the shared Scene.

        Args:
            q: Configuration to solve at (size model.nq).
            tasks: List of weighted tasks to optimize for.
            constraints: List of constraints to satisfy.
            barriers: List of barrier functions for safety constraints.
            delta_q: Pre-allocated numpy array for output (size = num_variables).
            regularization: Tikhonov regularization weight (default: 1e-12).

        Raises:
            RuntimeError: If the QP solver fails to find a solution.

        Example:
            q = np.array(scene.getCurrentJointPositions())
            oink.solveIk(q, tasks, constraints, barriers, delta_q)
        """

    @overload
    def solveIk(self, q: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')], tasks: Sequence[Task], constraints: Sequence[Constraints], delta_q: Annotated[NDArray[numpy.float64], dict(shape=(None,))], regularization: float = 1e-12) -> None:
        """
        Solve inverse kinematics at an explicitly supplied configuration, with constraints and no barriers.

        Args:
            q: Configuration to solve at (size model.nq).
            tasks: List of weighted tasks to optimize for.
            constraints: List of constraints to satisfy.
            delta_q: Pre-allocated numpy array for output (size = num_variables).
            regularization: Tikhonov regularization weight (default: 1e-12).
        """

    def solveIterativeIk(self, q_start: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')], goal_tasks: Sequence[Task], extra_tasks: Sequence[Task] = [], constraints: Sequence[Constraints] = [], barriers: Sequence[Barrier] = [], options: IterativeSolveOptions = ...) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')]:
        """
        Iterates solveIk() from q_start until every goal task is reached, with random restarts. Returns the full configuration; raises RuntimeError on failure.
        """

    def refreshContext(self) -> None:
        """Re-snapshots the solver's collision context from its scene."""

    def setRngSeed(self, seed: int) -> None:
        """
        Sets the seed for the random number generator (RNG)  for random restarts.
        """

    @overload
    def enforceBarriers(self, q: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')], barriers: Sequence[Barrier], delta_q: Annotated[NDArray[numpy.float64], dict(shape=(None,))], tolerance: float = 0.0) -> None:
        """
        Validate delta_q against barriers at an explicitly supplied configuration.

        As with solveIk, the primary entry point; the scene overload forwards here.

        Args:
            q: Configuration to evaluate at (size model.nq).
            barriers: List of barrier functions to check.
            delta_q: Full-model displacement to validate (size model.nv), modified in place.
            tolerance: Barrier violation tolerance (default: 0.0).
        """

    @overload
    def enforceBarriers(self, scene: roboplan.core._core_ext.Scene, barriers: Sequence[Barrier], delta_q: Annotated[NDArray[numpy.float64], dict(shape=(None,))], tolerance: float = 0.0) -> None:
        """
        Validate delta_q against barriers using forward kinematics.

        Post-solve safety check: evaluates the barriers at q + delta_q and, for every
        barrier that would be violated (and not improved by the step), zeroes the joints
        that affect it. Backs up the QP's linearized CBF constraint where its error is
        large (e.g., large jumps or near-boundary configurations).

        Args:
            scene: The scene; the check runs at its current joint positions.
            barriers: List of barrier functions to check.
            delta_q: Full-model displacement to validate (size = model.nv, not the
                     group's num_variables). Modified in place. Use
                     scene.toFullJointVelocities(group_name, delta_q_group) to scatter a
                     group-sized solveIk() result into the full vector.
            tolerance: Tolerance for barrier violation detection. A barrier is considered
                       violated if h(q + delta_q) < -tolerance. Default is 0.0.

        Raises:
            RuntimeError: If barrier evaluation fails (e.g., frame not found).

        Example:
            delta_q = np.zeros(oink.num_variables)
            oink.solveIk(scene, tasks, constraints, barriers, delta_q)
            delta_q_full = scene.toFullJointVelocities(group_name, delta_q)
            oink.enforceBarriers(scene, barriers, delta_q_full)
            q_next = scene.integrate(scene.getCurrentJointPositions(), delta_q_full)
        """
