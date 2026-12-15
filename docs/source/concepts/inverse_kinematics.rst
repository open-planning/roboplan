Inverse Kinematics
==================

RoboPlan provides two inverse kinematics solvers: a simple Jacobian-based solver and an optimal solver based on quadratic programming.

SimpleIK: Jacobian-Based Solver
-------------------------------

SimpleIK is a lightweight inverse kinematics solver that uses damped least squares (DLS), also known as the Levenberg-Marquardt algorithm.

Algorithm
^^^^^^^^^

At each iteration, SimpleIK computes joint velocities that minimize the Cartesian error:

.. math::

   \dot{q} = -A^T (A A^T + \lambda I)^{-1} e

Where:

- :math:`e = \log_6(T_{\text{goal}}^{-1} T_{\text{current}})` — 6D Cartesian error (position + orientation)
- :math:`A = \text{Jlog}_6(e) \, J` — the analytic (Gauss-Newton) task Jacobian
- :math:`J` — Frame Jacobian in ``LOCAL`` reference frame
- :math:`\lambda` — Damping factor for regularization

Chaining the frame Jacobian through the derivative of :math:`\log_6` makes the step account for the
SE(3) curvature of the error near the goal, which converges considerably faster than using the
frame Jacobian alone.

The joint configuration is updated via integration:

.. math::

   q \leftarrow q \oplus (\dot{q} \cdot \text{step\_size})

**Properties:**

- Supports multiple simultaneous goal frames
- Collision checking with random restarts on failure
- Convergence monitoring based on separate linear and angular error thresholds
- With ``fast_return = false``, runs through all restarts (or until ``max_time``) and returns the solution nearest the seed

Configuration
^^^^^^^^^^^^^

+-----------------------------+--------------------------------------+-----------+
| Parameter                   | Description                          | Default   |
+=============================+======================================+===========+
| ``group_name``              | Joint group to control               | ""        |
+-----------------------------+--------------------------------------+-----------+
| ``max_iters``               | Maximum iterations per attempt       | 100       |
+-----------------------------+--------------------------------------+-----------+
| ``max_time``                | Maximum computation time (seconds)   | 0.005     |
+-----------------------------+--------------------------------------+-----------+
| ``max_restarts``            | Number of random restarts on failure | 2         |
+-----------------------------+--------------------------------------+-----------+
| ``step_size``               | Integration step size                | 0.25      |
+-----------------------------+--------------------------------------+-----------+
| ``damping``                 | Damping factor :math:`\lambda`       | 0.001     |
+-----------------------------+--------------------------------------+-----------+
| ``max_linear_error_norm``   | Convergence threshold (meters)       | 0.001     |
+-----------------------------+--------------------------------------+-----------+
| ``max_angular_error_norm``  | Convergence threshold (radians)      | 0.001     |
+-----------------------------+--------------------------------------+-----------+
| ``check_collisions``        | Enable collision checking            | true      |
+-----------------------------+--------------------------------------+-----------+
| ``fast_return``             | Return the first solution found.     | true      |
+-----------------------------+--------------------------------------+-----------+

Usage Example
^^^^^^^^^^^^^

.. code-block:: python

   import numpy as np
   from pathlib import Path
   from roboplan.core import (
       Scene,
       JointConfiguration,
       CartesianConfiguration,
       loadUrdfSceneDescription,
   )
   from roboplan.simple_ik import SimpleIkOptions, SimpleIk

   # Setup
   scene = Scene("robot", loadUrdfSceneDescription(urdf_path, package_paths))
   scene.importSrdf(Path(srdf_path).read_text())

   options = SimpleIkOptions(
       group_name="arm",
       step_size=0.25,
       max_linear_error_norm=0.001,
       max_angular_error_norm=0.001,
       check_collisions=True
   )
   ik_solver = SimpleIk(scene, options)

   # Define goal
   goal = CartesianConfiguration()
   goal.base_frame = "base"
   goal.tip_frame = "tool0"
   goal.tform = target_transform  # 4x4 SE(3) matrix

   # Solve
   start = JointConfiguration()
   start.positions = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])  # initial configuration
   solution = JointConfiguration()

   success = ik_solver.solveIk(goal, start, solution)

.. _oink-solver:

OInK: Optimal Inverse Kinematics
--------------------------------

The OInK solver uses Quadratic Programming (QP) to compute joint displacements that achieve multiple objectives while respecting constraints and safety barriers.

QP Problem Formulation
^^^^^^^^^^^^^^^^^^^^^^

OInK solves the following QP at each control step, once per task priority level :math:`p` (see Task Priorities):

.. math::

   \min_{\Delta q} \quad \underbrace{\frac{1}{2} \sum_{k \in p} \| W_k (J_k \Delta q + \alpha_k e_k) \|^2}_{\text{Tasks}} + \underbrace{\frac{\lambda}{2} \|\Delta q\|^2}_{\text{Regularization}} + \underbrace{\sum_{b} \frac{r_b}{2\|J_b\|^2} \|\Delta q - \Delta q_{\text{safe}}\|^2}_{\text{Barrier Regularization}}

Subject to:

.. math::

   \underbrace{l \leq G_c \Delta q \leq u}_{\text{Hard Constraints}} \quad \text{and} \quad \underbrace{G_b \Delta q \leq h_b}_{\text{Barrier Constraints}} \quad \text{and} \quad \underbrace{W_k J_k \Delta q = W_k J_k \Delta q_{p_k}^*,\ \forall k : p_k < p}_{\text{Higher Priorities}}

Reformulated as:

.. math::

   \min_{\Delta q} \quad \frac{1}{2} \Delta q^T H \Delta q + c^T \Delta q

Where:

.. math::

   H = \lambda I + \sum_{k \in p} (J_k^T W_k^T W_k J_k + \mu_k I) + \sum_b \frac{r_b}{\|J_b\|^2} I

.. math::

   c = \sum_{k \in p} (-\alpha_k J_k^T W_k^T W_k e_k) + \sum_b \frac{-r_b}{\|J_b\|^2} \Delta q_{\text{safe}}

+---------------------+----------------------------------------------+--------------+
| Symbol              | Description                                  | Source       |
+=====================+==============================================+==============+
| :math:`\Delta q`    | Joint displacement (decision variable)       | —            |
+---------------------+----------------------------------------------+--------------+
| :math:`J_k, e_k,`   | Task Jacobian, error, weight matrix          | Tasks        |
| :math:`W_k`         |                                              |              |
+---------------------+----------------------------------------------+--------------+
| :math:`\alpha_k`    | Task gain (low-pass filter)                  | Tasks        |
+---------------------+----------------------------------------------+--------------+
|:math:`\Delta q_p^*` | Solution of priority level :math:`p`         | Tasks        |
|                     |                                              | (priority)   |
+---------------------+----------------------------------------------+--------------+
| :math:`\mu_k`       | Levenberg-Marquardt damping,                 | Tasks        |
|                     | :math:`\mu_k = \lambda_{\text{LM},k}         |              |
|                     | \|W_k \alpha_k e_k\|^2`                      |              |
+---------------------+----------------------------------------------+--------------+
| :math:`\lambda`     | Tikhonov regularization                      | Solver       |
+---------------------+----------------------------------------------+--------------+
| :math:`G_c, l, u`   | Hard constraint matrix and bounds            | Constraints  |
+---------------------+----------------------------------------------+--------------+
| :math:`G_b, h_b`    | Barrier constraint matrix and bounds         | Barriers     |
+---------------------+----------------------------------------------+--------------+
| :math:`r_b, J_b`    | Safe displacement gain and barrier           | Barriers     |
|                     | Jacobian                                     |              |
+---------------------+----------------------------------------------+--------------+

Task Priorities
^^^^^^^^^^^^^^^

Each task carries an integer ``priority`` (default ``1`` = highest).
Priority levels are solved as a lexicographic cascade of QPs, highest first.
Each level keeps all constraints and barriers, and searches only the nullspace :math:`Z` of every higher-priority task's weighted Jacobian, :math:`\Delta q = \Delta q_{p-1}^* + Z z`.
This holds the weighted task velocity :math:`W_k J_k \Delta q` of every higher-priority task exactly at the value its level achieved.
With a nonzero ``singularity_threshold``, directions where a task's weighted Jacobian has singular values below the threshold stay open to lower levels, at a soft cost of :math:`\|W_k J_k (\Delta q - \Delta q_k^*)\|^2 / \text{threshold}^2`.
A lower level can therefore only use the freedom the higher levels leave, and an inequality constraint restricts it only where that constraint is active.
A single-priority problem is a single QP; each extra level costs one more QP solve.

Tasks **at the same priority level** are combined linearly through their weights.

Tasks
^^^^^

Tasks define optimization objectives through Jacobians and errors.

FrameTask
"""""""""

Tracks a target 6-DOF pose (position + orientation).

**Error computation:**

.. math::

   e_{\text{pos}} = p_{\text{target}} - p_{\text{current}}

.. math::

   e_{\text{rot}} = R_{\text{current}} \cdot \log_3(R_{\text{current}}^T R_{\text{target}})

**Error saturation** (prevents large jumps that invalidate CBF linearization):

.. math::

   e_{\text{saturated}} = e_{\max} \cdot \tanh\left(\frac{\|e\|}{e_{\max}}\right) \cdot \frac{e}{\|e\|}

**Jacobian:** Frame Jacobian in ``LOCAL_WORLD_ALIGNED`` coordinates, negated so QP moves toward target.

**Weight matrix:**

.. math::

   W = \text{diag}(\sqrt{w_{\text{pos}}} \cdot I_3, \sqrt{w_{\text{rot}}} \cdot I_3)

+------------------------------+-----------------------------------------------------+-----------+
| Parameter                    | Description                                         | Default   |
+==============================+=====================================================+===========+
| ``position_cost``            | Position error weight                               | 1.0       |
+------------------------------+-----------------------------------------------------+-----------+
| ``orientation_cost``         | Orientation error weight                            | 1.0       |
+------------------------------+-----------------------------------------------------+-----------+
| ``task_gain``                | Low-pass filter gain :math:`\alpha`                 | 1.0       |
+------------------------------+-----------------------------------------------------+-----------+
| ``lm_damping``               | Levenberg-Marquardt damping                         | 0.0       |
+------------------------------+-----------------------------------------------------+-----------+
| ``position_saturation``      | Per-step error cap (meters)                         | ∞         |
+------------------------------+-----------------------------------------------------+-----------+
| ``orientation_saturation``   | Per-step error cap (radians)                        | ∞         |
+------------------------------+-----------------------------------------------------+-----------+
| ``position_tolerance``       | Convergence tolerance (meters)                      | 0.001     |
+------------------------------+-----------------------------------------------------+-----------+
| ``orientation_tolerance``    | Convergence tolerance (radians)                     | 0.001     |
+------------------------------+-----------------------------------------------------+-----------+
| ``priority``                 | Priority level (1 = highest; see Task Priorities)   | 1         |
+------------------------------+-----------------------------------------------------+-----------+
| ``singularity_threshold``    | Damps directions of :math:`WJ` with singular values | 0.0       |
|                              | below this (0 = disabled)                           |           |
+------------------------------+-----------------------------------------------------+-----------+

ConfigurationTask
"""""""""""""""""

Drives toward a target joint configuration, or regularizes toward a nominal one in the nullspace.

**Error:** Manifold-aware difference: :math:`e = \text{difference}(q, q_{\text{target}})`

**Jacobian:** :math:`J = -I` (negative identity)

**Weight matrix:** :math:`W = \text{diag}(\sqrt{w_1}, \ldots, \sqrt{w_{n_v}})`

Also accepts ``task_gain``, ``lm_damping``, and ``priority`` (defaults match ``FrameTaskOptions``).
A common pattern is a ConfigurationTask at ``priority=2`` as a posture regularizer that does not interfere with a higher-priority FrameTask.

Constraints vs Barriers
^^^^^^^^^^^^^^^^^^^^^^^

Hard Constraints
""""""""""""""""

Hard constraints enforce **strict bounds** that the QP solver cannot violate:

.. math::

   G \cdot \Delta q \leq h

**Properties:**

- Exact enforcement — the solution always satisfies the constraint
- State-independent bounds — same restriction regardless of distance to limit
- No Jacobian needed for joint-space constraints
- QP becomes infeasible if constraints conflict

**Use for:** Physical actuator limits, joint position/velocity bounds

Control Barrier Functions (Barriers)
"""""""""""""""""""""""""""""""""""""

Barriers enforce **forward invariance** of a safe set through a differential condition:

.. math::

   \dot{h}(q) + \alpha(h(q)) \geq 0

In discrete time:

.. math::

   \frac{J_h \cdot \Delta q}{\Delta t} + \alpha(h(q)) \geq 0 \quad \Rightarrow \quad -J_h \cdot \Delta q \leq \Delta t \cdot \alpha(h(q))

**Properties:**

- State-dependent bounds — more freedom far from boundary, tighter near it
- Smooth behavior — graceful slowdown instead of abrupt stop
- Requires Jacobian computation
- Always feasible (soft constraint via class-K function)
- Subject to linearization error in discrete time

**Use for:** Cartesian position bounds, collision avoidance, workspace constraints

Comparison
""""""""""

+------------------------+------------------------------------+--------------------------------------+
| Aspect                 | Hard Constraint                    | Barrier (CBF)                        |
+========================+====================================+======================================+
| **Formulation**        | :math:`\Delta q \leq` constant     | :math:`J \cdot \Delta q \leq`        |
|                        |                                    | :math:`f(\text{distance})`           |
+------------------------+------------------------------------+--------------------------------------+
| **Near boundary**      | Same restriction                   | Tighter (slows down)                 |
+------------------------+------------------------------------+--------------------------------------+
| **Far from boundary**  | Same restriction                   | Looser (more freedom)                |
+------------------------+------------------------------------+--------------------------------------+
| **Enforcement**        | Exact                              | Approximate (linearization)          |
+------------------------+------------------------------------+--------------------------------------+
| **Feasibility**        | Can fail (conflicting constraints) | Always feasible (class-K function)   |
+------------------------+------------------------------------+--------------------------------------+
| **Behavior**           | Abrupt at limit                    | Smooth approach                      |
+------------------------+------------------------------------+--------------------------------------+
| **Computation**        | Simple                             | Requires Jacobian                    |
+------------------------+------------------------------------+--------------------------------------+

Constraint Details
^^^^^^^^^^^^^^^^^^

VelocityLimit
"""""""""""""

Enforces maximum joint velocities as hard bounds:

.. math::

   -\Delta t \cdot v_{\max} \leq \Delta q \leq \Delta t \cdot v_{\max}

PositionLimit
"""""""""""""

Restricts motion based on distance to joint limits (the model's, or custom ``joint_lower_limits``/``joint_upper_limits``):

.. math::

   -\gamma \max(q - q_{\min}, -p_{\max}) \leq \Delta q \leq \gamma \max(q_{\max} - q, -p_{\max})

The gain :math:`\gamma \in (0, 1]` controls aggressiveness. As :math:`q \to q_{\max}`, the upper bound :math:`\to 0`.
``max_pullback`` (:math:`p_{\max}`, default 0) sets how far per step a joint outside the limits is pulled back inside.
Since ``solveIterativeIk`` only accepts solutions within the limits, set it above 0 whenever the start or a random restart may be outside them.

AccelerationLimit
"""""""""""""""""

Bounds how fast the joint velocity may change between successive control steps, so the executed motion does not jerk. Inspired by `pink.limits.AccelerationLimit <https://github.com/stephane-caron/pink/blob/main/pink/limits/acceleration_limit.py>`_.

It combines up to three box bounds on :math:`\Delta q` and takes the tighter per joint:

**1. Finite-difference acceleration bound**, centered on the previous step's displacement :math:`\Delta q_{\text{prev}}`:

.. math::

   -a_{\max} \leq \frac{\Delta q / \Delta t - \Delta q_{\text{prev}} / \Delta t}{\Delta t} \leq a_{\max}
   \quad \Longleftrightarrow \quad
   \Delta q_{\text{prev}} - a_{\max} \Delta t^2 \leq \Delta q \leq \Delta q_{\text{prev}} + a_{\max} \Delta t^2

**2. "Braking distance" toward the joint position limits**, so the velocity can always be brought to zero before reaching a limit (Flacco et al. 2015; Del Prete 2018):

.. math::

   -\Delta t \sqrt{2 a_{\max} (q - q_{\min})} \leq \Delta q \leq \Delta t \sqrt{2 a_{\max} (q_{\max} - q)}

**3. "Braking distance" toward the task target** (optional), which is the same law applied to the remaining displacement :math:`\Delta q_{\text{target}}` rather than to a position limit:

.. math::

   |\Delta q| \leq \Delta t \sqrt{2 a_{\max} |\Delta q_{\text{target}}|}
   \qquad \text{(on the side facing the target)}

This bound is active only while a target displacement has been supplied via ``setTargetDisplacement()``.
A task-only solve gives the right value — it is the QP objective's unconstrained minimizer :math:`-H^{-1} c`, i.e., the step that would zero the task errors outright:

.. code-block:: python

   oink.solveIk(scene, tasks, delta_q_target)          # no constraints, no barriers
   accel_limit.setTargetDisplacement(delta_q_target)
   oink.solveIk(scene, tasks, constraints, barriers, delta_q)

Call it once per control step, before solving.
``clearTargetDisplacement()`` or ``reset()`` turns the bound back off.

The previous displacement is :math:`\Delta q_{\text{prev}} = v_{\text{prev}} \cdot \Delta t`.
Call ``setLastVelocity(v_prev)`` once per control step (before solving) with the velocity that was just integrated, so the bound is centered on the latest velocity.

.. note::

   The braking bounds are never allowed to tighten past what :math:`a_{\max}` can actually achieve in one step, so a row can never come out infeasible.
   Without that clamp, a joint approaching a limit (or one that has just overshot its target) could be asked for a deceleration it cannot deliver, and the QP would resolve the contradiction arbitrarily.

FrameVelocityLimit
""""""""""""""""""

The Cartesian counterpart of ``VelocityLimit``: bounds the spatial velocity (twist) of a frame, such as a tool frame, instead of the joint velocities.
This is a common safety requirement for collaborative arms and teleoperation, where the speed of the tool matters more than the speed of any one joint.

With :math:`J` the frame Jacobian of the joint group, expressed in world-aligned axes at the frame origin (Pinocchio's ``LOCAL_WORLD_ALIGNED``), the twist over one step is :math:`J \Delta q / \Delta t`, so:

.. math::

   -\Delta t \cdot v_{\max} \leq J \Delta q \leq \Delta t \cdot v_{\max}

with one row per twist component :math:`[v_x, v_y, v_z, \omega_x, \omega_y, \omega_z]`.
The bound is per axis, so the speed along a diagonal can reach :math:`\sqrt{3}` times the per-axis value.
An infinite entry leaves that axis free, e.g., to limit only the linear speed of the tool.

An optional ``base_frame`` measures the twist relative to another frame instead of the universe frame, e.g., the tool relative to a mobile base.
:math:`J` is then the relative frame Jacobian (as used by ``FrameTask`` with a base frame), rotated into the base frame's axes, so :math:`v_{\max}` is given along the base frame's axes and motion that carries the frame and the base together is not limited.

Cartesian and joint limits combine: each step satisfies all of them, so the tool moves no faster than its Cartesian limit and no joint moves faster than its own limit.
``roboplan_examples/python/example_oink.py`` shows this with ``--max-tool-linear-speed``.

RelativePoseConstraint
""""""""""""""""""""""

Keeps the pose :math:`T_{ab}` of frame :math:`b` relative to frame :math:`a` within a per-axis tolerance of a target :math:`T^*`.
This is useful, for example, to move two end effectors in tandem while holding a rigid object.

The error :math:`e = [R^{*T}(p_{ab} - p^*),\ \log_3(R^{*T} R_{ab})]` is expressed in the target frame and linearized:

.. math::

   -\text{tol} - e + (1 - g)\min(v, 0) \leq J_e \Delta q \leq \text{tol} - e + (1 - g)\max(v, 0)

where :math:`v` is the excess error outside the tolerance box and :math:`g` is the gain.
Inside the box the error stays inside; outside it, each step removes at least a fraction :math:`g` of the excess.
A gain below 1 lets a constraint that starts far from satisfied close the error over several steps instead of demanding it all at once.
An infinite tolerance leaves that axis free.

A heavily weighted FrameTask with ``base_frame`` set to frame :math:`a` does the same job without the hard tolerance.
Prefer the constraint when the tolerance must hold; prefer the task when the pair may be dragged out of reach, since a hard constraint cannot be damped there.
``roboplan_examples/python/example_oink_relative_pose.py`` compares the two.

Barrier Details
^^^^^^^^^^^^^^^

PositionBarrier
"""""""""""""""

Keeps a frame within an axis-aligned bounding box using CBF constraints.

**Barrier function** (for lower bound on axis :math:`i`):

.. math::

   h_i(q) = p_i(q) - p_{\min,i}

**Barrier Jacobian:**

.. math::

   J_{h_i} = J_{\text{frame},i}(q) \quad \text{(row } i \text{ of frame Jacobian)}

**QP constraint** (using saturating class-K function):

.. math::

   -\frac{J_{h_i} \cdot \Delta q}{\Delta t} \leq \gamma \cdot \frac{h_i - m}{1 + |h_i - m|}

Where:

- :math:`\gamma` — barrier gain (aggressiveness)
- :math:`m` — safety margin (conservative buffer for linearization error).
  It shifts the barrier so it begins to resist motion at :math:`h_i = m` rather than at :math:`h_i = 0`.

**Safe displacement regularization** adds to the objective:

.. math::

   \frac{r}{2\|J_h\|^2} \|\Delta q - \Delta q_{\text{safe}}\|^2

This pulls the step toward :math:`\Delta q_{\text{safe}}` near boundaries.
The built-in barriers use the default of zero, so it acts as damping.

+-------------------------------+-------------------------------------+-----------+
| Parameter                     | Description                         | Default   |
+===============================+=====================================+===========+
| ``gain``                      | Class-K function gain               | 1.0       |
|                               | :math:`\gamma`                      |           |
+-------------------------------+-------------------------------------+-----------+
| ``dt``                        | Control timestep                    | required  |
+-------------------------------+-------------------------------------+-----------+
| ``safe_displacement_gain``    | Regularization weight :math:`r`     | 1.0       |
+-------------------------------+-------------------------------------+-----------+
| ``safety_margin``             | Conservative buffer :math:`m`       | 0.0       |
+-------------------------------+-------------------------------------+-----------+
| ``axis_selection``            | Enable/disable per-axis constraints | all       |
+-------------------------------+-------------------------------------+-----------+

SelfCollisionBarrier
""""""""""""""""""""

Keeps the closest pairs of bodies in the robot's collision model from interpenetrating, by enforcing a minimum signed distance on each tracked pair.
Distances come from the narrow-phase collision check on the scene's collision model.

**Barrier function** (for the :math:`i`-th closest collision pair):

.. math::

   h_i(q) = d_i(q) - d_{\min}

where :math:`d_i(q)` is the signed distance between the two geometries in pair :math:`i`.
Pairs are re-selected at every call: at each step the ``n_collision_pairs`` smallest distances across the full collision model become the active constraints.

**Barrier Jacobian** (built from witness points and parent-joint Jacobians):

.. math::

   J_{h_i} = n^T J^{(1)}_p + (r_1 \times n)^T J^{(1)}_w
           - n^T J^{(2)}_p - (r_2 \times n)^T J^{(2)}_w

Where:

- :math:`n` — unit vector from witness point 1 to witness point 2 (world frame)
- :math:`r_k` — vector from joint :math:`k`'s origin to its witness point (lever arm)
- :math:`J^{(k)}_p, J^{(k)}_w` — linear and angular parts of joint :math:`k`'s ``LOCAL_WORLD_ALIGNED`` Jacobian

If the witness points coincide (:math:`d_i \approx 0`) the contact normal is undefined;
that Jacobian row is zeroed so the barrier degrades gracefully instead of producing NaNs.

The same safe-displacement regularization described for ``PositionBarrier`` applies.

The control timestep ``dt`` is passed directly to the constructor; everything else is set through a ``SelfCollisionBarrierOptions`` struct:

+-----------------------------+----------------------------------------+-----------+
| Parameter                   | Description                            | Default   |
+=============================+========================================+===========+
| ``n_collision_pairs``       | Number of closest pairs to constrain   | 1         |
|                             | (clipped to the number of pairs in     |           |
|                             | the collision model)                   |           |
+-----------------------------+----------------------------------------+-----------+
| ``d_min``                   | Minimum allowed distance               | 0.02      |
|                             | :math:`d_{\min}` (meters)              |           |
+-----------------------------+----------------------------------------+-----------+
| ``d_max``                   | Broadphase cull distance (meters);     | 0.25      |
|                             | pairs whose bounding boxes are farther |           |
|                             | apart skip the exact distance query.   |           |
|                             | ``None`` disables culling.             |           |
+-----------------------------+----------------------------------------+-----------+
| ``gain``                    | Class-K function gain :math:`\gamma`   | 1.0       |
+-----------------------------+----------------------------------------+-----------+
| ``safe_displacement_gain``  | Regularization weight :math:`r`        | 1.0       |
+-----------------------------+----------------------------------------+-----------+
| ``safety_margin``           | Conservative buffer :math:`m`          | 0.0       |
+-----------------------------+----------------------------------------+-----------+

.. note::

   Narrow-phase distance queries dominate the per-solve cost, and ``d_max`` culls the pairs that are far apart.
   Pick the smallest ``n_collision_pairs`` that still covers the pairs you expect to be active.
   The post-solve ``enforceBarriers()`` check only re-evaluates this active set, so over-sizing ``n_collision_pairs`` makes both the QP assembly and the FK validation slower.

   ``d_max`` is a performance bound, not a separation limit: pairs beyond it exert no influence on the barrier.
   Keep it comfortably larger than the distances at which the barrier actively pushes (a few times ``d_min``) and it will not change the solution.

   Prefer robot models with simplified collision meshes (e.g., convex hulls or geometric primitives); high-detail meshes dramatically increase solve time.

Linearization Error and ``enforceBarriers()``
""""""""""""""""""""""""""""""""""""""""""""""

The CBF constraint is based on a first-order Taylor expansion:

.. math::

   h(q + \Delta q) \approx h(q) + J_h \cdot \Delta q

This has :math:`O(\|\Delta q\|^2)` error. Near boundaries with large commands, the linearized constraint can be satisfied while the actual barrier is violated.

``enforceBarriers()`` provides a post-solve safety check using forward kinematics:

.. code-block:: cpp

   // After solving QP
   oink.solveIk(scene, tasks, constraints, barriers, delta_q);

   // Validate using FK: zero the joints of barriers the step violates (h(q + delta_q) < -tolerance) without improving
   oink.enforceBarriers(scene, barriers, delta_q, tolerance);

Implementation Notes
^^^^^^^^^^^^^^^^^^^^

Numerical Properties
""""""""""""""""""""

- **Positive definiteness**: Guaranteed by Tikhonov regularization :math:`\lambda I`
- **Convexity**: Quadratic objective + linear constraints → unique global optimum
- **Weight scaling**: Applied as :math:`\sqrt{w}` for better conditioning

Solver
""""""

OInK uses `ProxQP <https://github.com/Simple-Robotics/proxsuite>`_ (dense backend) with:

- Dense accumulation of :math:`H` and :math:`c` (no sparse conversion needed)
- Warm-starting between iterations with the previous solution
- Workspace caching for constraints
- Closest-feasible solving when the QP is primal-infeasible (see
  ``OinkSettings.primal_infeasibility_solving``), so a violated barrier conflicting with
  velocity limits degrades gracefully instead of failing the solve

Usage Example
^^^^^^^^^^^^^

.. code-block:: python

   import numpy as np
   from roboplan.core import Scene, CartesianConfiguration, loadUrdfSceneDescriptionFromXml
   from roboplan.optimal_ik import (
       AccelerationLimit,
       ConfigurationTask, ConfigurationTaskOptions,
       FrameTask, FrameTaskOptions, FrameVelocityLimit,
       Oink, PositionLimit, VelocityLimit,
       PositionBarrier, SelfCollisionBarrier, SelfCollisionBarrierOptions,
   )

   # Scene + solver. urdf/srdf are XML strings (e.g. from xacro.process_file(...).toxml()).
   scene = Scene("robot", loadUrdfSceneDescriptionFromXml(urdf_xml, package_paths))
   scene.importSrdf(srdf_xml)
   oink = Oink(scene, group_name="arm")
   nv = len(oink.v_indices)                  # joint-group velocity dimension
   dt = 0.01

   # Primary task: track an SE(3) target with the end-effector frame.
   goal = CartesianConfiguration()
   goal.base_frame = "base_link"
   goal.tip_frame = "tool0"
   goal.tform = target_transform             # 4x4 SE(3) matrix

   frame_task = FrameTask(oink, scene, goal, FrameTaskOptions(
       position_cost=1.0,
       orientation_cost=0.1,
       task_gain=1.0,
       lm_damping=0.01,
       position_saturation=0.1,  # caps each step; unneeded with a VelocityLimit
   ))

   # Lower-priority posture regularization. priority=2 solves it after the FrameTask,
   # so it only uses the redundant DoF the EE task leaves free.
   posture_task = ConfigurationTask(
       oink,
       q_nominal[oink.q_indices],
       np.full(nv, 0.05),
       ConfigurationTaskOptions(priority=2),
   )
   tasks = [frame_task, posture_task]

   # Hard constraints (exact enforcement).
   constraints = [
       PositionLimit(oink, gain=1.0),
       VelocityLimit(oink, dt, v_max=np.ones(nv)),
       # Optional: bound joint acceleration. Call accel_limit.setLastVelocity(delta_q / dt)
       # at the top of every control step (before solveIk) so the bound tracks the last velocity.
       AccelerationLimit(oink, dt, a_max=np.full(nv, 5.0)),
       # Optional: bound the tool's linear speed to 0.25 m/s per axis, leaving rotation free.
       FrameVelocityLimit(oink, scene, "tool0", dt,
                          v_max=np.array([0.25, 0.25, 0.25, np.inf, np.inf, np.inf])),
   ]

   # Barriers (smooth safety).
   barriers = [
       PositionBarrier(
           oink, scene,
           frame_name="tool0",
           p_min=np.array([-0.5, -0.5, 0.1]),
           p_max=np.array([0.5, 0.5, 1.0]),
           dt=dt,
           gain=5.0,
           safety_margin=0.01,
       ),
       SelfCollisionBarrier(
           oink, scene, dt,
           SelfCollisionBarrierOptions(
               n_collision_pairs=4,          # track the 4 closest pairs each step
               gain=0.01,
               d_min=0.02,
           ),
       ),
   ]

   # One control step.
   delta_q = np.zeros(nv)
   oink.solveIk(scene, tasks, constraints, barriers, delta_q, regularization=1e-6)

   # enforceBarriers and integrate work on full-model velocity vectors. When the joint
   # group is a subset of the model, scatter the group's displacement into the full
   # vector first (non-group joints are zero).
   delta_q_full = scene.toFullJointVelocities("arm", delta_q)

   # Optional FK-based safety check: zeros the joints of any barrier that would be violated.
   oink.enforceBarriers(scene, barriers, delta_q_full)

   q_next = scene.integrate(scene.getCurrentJointPositions(), delta_q_full)
   scene.setJointPositions(q_next)

Iterative Solves
^^^^^^^^^^^^^^^^

``solveIk`` computes one step.
``solveIterativeIk`` repeats it from a start configuration until every *goal task* is within its own tolerance, every constraint's ``computeViolation`` is within tolerance, and every barrier is non-negative.
It restarts from a random configuration when the error stops improving short of that.
Each task reports its progress through ``normalizedError``, its error divided by its own tolerances (e.g., ``position_tolerance`` and ``orientation_tolerance`` on a ``FrameTask``), so a value of at most 1 means reached; a custom task implements this alongside ``computeError``.
Tasks that only regularize, such as a nullspace ``ConfigurationTask``, go in ``extra_tasks`` so they are solved but not required to converge.
While collision avoidance during solves is opt-in through a ``SelfCollisionBarrier``, this barrier only evaluates its closest pairs, so ``check_collisions=True`` adds a full collision check of the solution.

.. code-block:: python

   from roboplan.optimal_ik import IterativeSolveOptions

   options = IterativeSolveOptions()
   options.max_restarts = 5
   q_solution = oink.solveIterativeIk(
       q_start, [frame_task], extra_tasks=[posture_task],
       constraints=constraints, barriers=barriers, options=options,
   )  # raises RuntimeError if no solution is found

A hard ``RelativePoseConstraint`` pulls a random restart back onto its manifold, so a bimanual grasp can be solved with one goal task for one hand and the constraint holding the other.
``fast_return=False`` keeps iterating past the tolerances while the error still improves; the Cartesian planner uses this to resolve each path sample to the solver's precision.
