#pragma once

#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Eigenvalues>
#include <tl/expected.hpp>

#include <roboplan/core/scene.hpp>
#include <roboplan/core/scene_context.hpp>
#include <roboplan/core/types.hpp>

#include <roboplan_oink/detail/qp_solver_fwd.hpp>
#include <roboplan_oink/oink_settings.hpp>

namespace roboplan {

/// @brief Infinity value used for unbounded QP constraint bounds.
constexpr double kInfinity = std::numeric_limits<double>::infinity();

/// @brief Samples the configuration that a restart of Oink::solveIterativeIk() starts from.
/// @details Joints outside the solver's group are not solved for, so they stay as sampled.
/// @param q_start The full configuration the solve started from (size model.nq).
/// @param context The solver's context. Draw from its RNG for Oink::setRngSeed() to apply.
/// @return The full configuration to restart from (size model.nq), or std::nullopt to skip the
/// restart.
using RestartSampler = std::function<std::optional<Eigen::VectorXd>(const Eigen::VectorXd& q_start,
                                                                    SceneContext& context)>;

/// @brief Options for Oink::solveIterativeIk().
struct IterativeSolveOptions {
  /// @brief Max iterations for one try of the solver.
  size_t max_iters = 100;

  /// @brief Max total computation time, in seconds.
  double max_time = 0.05;

  /// @brief Maximum number of random restarts until success.
  size_t max_restarts = 2;

  /// @brief An iteration counts as stagnant unless it shrinks the error to below this fraction of
  /// the best so far.
  double stagnation_improvement = 0.99;

  /// @brief Consecutive stagnant iterations after which an attempt gives up and restarts.
  size_t max_stagnant_iters = 5;

  /// @brief The maximum norm of any Constraints::computeViolation() at the solution.
  double max_constraint_violation_norm = 1e-4;

  /// @brief Tikhonov regularization weight passed to each solveIk() step.
  double regularization = 1e-12;

  /// @brief Whether to also require the solution to be collision-free over every collision pair.
  /// @details A SelfCollisionBarrier only evaluates its closest pairs, so this is the full check.
  bool check_collisions = false;

  /// @brief If true, returns the first configuration within the tolerances.
  /// @details Otherwise keeps iterating while the error still improves, so the result is as
  /// accurate as the solver can make it.
  bool fast_return = true;

  /// @brief Samples the configuration each restart starts from (for example, to keep the base of a
  /// mobile manipulator near the start). If empty, all the joints of the group are randomized.
  RestartSampler restart_sampler = {};
};

/// @brief Abstract base class for IK tasks.
///
/// Each task owns pre-allocated storage for Jacobian, error, and H_dense matrices.
/// Subclasses must:
/// 1. Call initializeStorage() in their constructor with correct dimensions
/// 2. Implement computeJacobian() to fill jacobian_container
/// 3. Implement computeError() to fill error_container
struct Task {
  Task(int task_priority, Eigen::MatrixXd weight_matrix, double task_gain = 1.0,
       double lm_damp = 0.0)
      : gain(task_gain), weight(weight_matrix), lm_damping(lm_damp), priority(task_priority) {
    if (priority < 1) {
      throw std::invalid_argument("Task priority must be >= 1");
    }
  }
  virtual ~Task() = default;

  /// @brief Initialize pre-allocated storage with correct dimensions.
  /// @param task_rows Number of rows for the task (e.g., 6 for SE(3), nv for configuration)
  /// @param num_vars Number of optimization variables (the joint group's velocity DOFs)
  void initializeStorage(int task_rows, int num_vars) {
    num_variables = num_vars;
    jacobian_container = Eigen::MatrixXd::Zero(task_rows, num_vars);
    error_container = Eigen::VectorXd::Zero(task_rows);
    H_dense = Eigen::MatrixXd::Zero(num_vars, num_vars);
    weighted_jacobian = Eigen::MatrixXd::Zero(task_rows, num_vars);
    weighted_error = Eigen::VectorXd::Zero(task_rows);
  }

  /// @brief Compute the task Jacobian and store in jacobian_container.
  /// @param context The context supplying the configuration and the kinematics scratch to write.
  /// @return void on success, error message on failure.
  virtual tl::expected<void, std::string> computeJacobian(const SceneContext& context) = 0;

  /// @brief Compute the task error and store in error_container.
  /// @param context The context supplying the configuration and the frame placements to read.
  /// @return void on success, error message on failure.
  virtual tl::expected<void, std::string> computeError(const SceneContext& context) = 0;

  /// @brief The error from the last computeError() relative to this task's own tolerance, so a
  /// value of at most 1 means the task is reached. Used by Oink::solveIterativeIk().
  virtual double normalizedError() const = 0;

  /// @brief Called by Oink::solveIterativeIk() at the start of each attempt, restarts included.
  /// @param q_attempt_start The full configuration the attempt starts from (size model.nq).
  virtual void startAttempt(const Eigen::VectorXd& /*q_attempt_start*/) {}

  /// @brief Compute QP objective matrices (H, c) for this task.
  ///
  /// Computes the contribution of this task to the quadratic program objective:
  ///     minimize  ½ ‖J Δq + α e‖²_W
  ///
  /// This is equivalent to:
  ///     minimize  ½ Δq^T H Δq + c^T Δq
  ///
  /// Where:
  /// - J: Task Jacobian matrix
  /// - Δq: Configuration displacement
  /// - α: Task gain for low-pass filtering
  /// - e: Task error vector
  /// - W: Weight matrix for cost normalization
  ///
  /// The outputs are:
  /// - H = J_w^T J_w + μ I  (num_variables x num_variables Hessian matrix)
  /// - c = -J_w^T e_w       (num_variables x 1 linear term)
  ///
  /// Where J_w = W*J, e_w = -α*W*e, and μ = lm_damping·‖e_w‖² is the Levenberg-Marquardt damping.
  /// @param context The context supplying the configuration and the kinematics scratch.
  /// @param H Output Hessian matrix
  /// @param c Output linear cost term
  /// @return void on success, error message on failure.
  tl::expected<void, std::string> computeQpObjective(const SceneContext& context,
                                                     Eigen::MatrixXd& H, Eigen::VectorXd& c);

  const double gain = 1.0;        // Task gain for low-pass filtering
  const Eigen::MatrixXd weight;   // Weight matrix for cost normalization
  const double lm_damping = 0.0;  // Levenberg-Marquardt damping
  const int priority = 1;         // Priority level (1 = highest; lower priorities are projected
                                  // into the nullspace of higher ones)
  int num_variables = 0;          // Number of optimization variables

  /// @brief Singular values of the weighted Jacobian below this are damped: the corresponding
  /// Hessian eigenvalues are floored at threshold², so the step gain in a near-singular direction
  /// never exceeds 1/threshold. Lower priority levels may use those directions, at a cost of
  /// ‖W J Δq‖²/threshold². 0 disables both.
  double singularity_threshold = 0.0;

  /// @brief Pre-allocated Jacobian container (task_rows × num_variables).
  Eigen::MatrixXd jacobian_container;

  /// @brief Pre-allocated error container (task_rows).
  Eigen::VectorXd error_container;

  /// @brief Pre-allocated W·J (task_rows × num_variables) and W·(α·e) (task_rows).
  Eigen::MatrixXd weighted_jacobian;
  Eigen::VectorXd weighted_error;

  /// @brief Pre-allocated dense Hessian matrix (num_variables × num_variables).
  Eigen::MatrixXd H_dense;
};

struct Constraints {
  virtual ~Constraints() = default;

  /// @brief Get the number of constraint rows this constraint will produce
  /// @param context The context (unused; the row count is fixed at construction).
  /// @return Number of constraint rows
  virtual int getNumConstraints(const SceneContext& context) const = 0;

  /// @brief Compute QP constraint matrices using pre-allocated workspace views
  ///
  /// The output parameters are Eigen::Ref views into pre-allocated workspace memory, already
  /// sized to getNumConstraints() rows. Implementations should fill the entire view.
  ///
  /// @param context The context supplying the configuration and the kinematics scratch.
  /// @param constraint_matrix Output constraint matrix G (num_constraints × num_variables)
  /// @param lower_bounds Output lower bounds vector (num_constraints)
  /// @param upper_bounds Output upper bounds vector (num_constraints)
  /// @return void on success, error message on failure
  virtual tl::expected<void, std::string>
  computeQpConstraints(const SceneContext& context, Eigen::Ref<Eigen::MatrixXd> constraint_matrix,
                       Eigen::Ref<Eigen::VectorXd> lower_bounds,
                       Eigen::Ref<Eigen::VectorXd> upper_bounds) const = 0;

  /// @brief Per-row violation of the constraint at the context's configuration: how far each row
  /// lies outside its bounds, zero when satisfied.
  /// @details Per-step constraints (e.g. velocity limits) hold by construction after a step
  /// is integrated, so the default returns an empty vector.
  virtual Eigen::VectorXd computeViolation(const SceneContext& /*context*/) const {
    return Eigen::VectorXd();
  }
};

/// @brief Abstract base class for Control Barrier Functions
///
/// Barriers enforce safety constraints derived from the CBF condition:
///
///   Standard CBF:     ḣ(q) + α(h(q)) ≥ 0
///   Discrete time:    J_h · δq/dt + α(h(q)) ≥ 0
///   Rearranging:      -J_h · δq ≤ dt · α(h(q))
///   QP form:          G · δq ≤ b  where G = -J_h/dt, b = α(h(q))
///
/// Uses a saturating class-K function: α(h) = γ·h / (1 + |h|)
/// This bounds the recovery force far from the boundary while giving smooth, proportional
/// behavior near it.
///
/// Safe displacement regularization adds a QP objective term:
///   (safe_displacement_gain / (2·‖J_h‖²)) · ‖δq - δq_safe‖²
///
/// This encourages the robot to move toward a known safe configuration when near
/// constraint boundaries. The weighting by 1/‖J_h‖² normalizes the contribution
/// based on how sensitive the barrier is to joint motion.
///
/// When safety_margin > 0, the CBF constraint is tightened by this amount: the barrier
/// begins to resist motion at h = safety_margin rather than h = 0, which compensates for
/// linearization error in the discrete-time formulation.
struct Barrier {
  /// @brief Constructor with barrier parameters
  /// @param gain Barrier gain (gamma), controls aggressiveness
  /// @param dt Timestep for discrete-time formulation (must match control loop period)
  /// @param safe_displacement_gain Gain for safe displacement regularization
  /// @param safety_margin Conservative margin for hard constraint guarantee (default 0.0)
  explicit Barrier(double gain, double dt, double safe_displacement_gain = 1.0,
                   double safety_margin = 0.0);

  /// @brief Initialize pre-allocated storage
  /// @param num_barriers Number of barrier constraints this barrier produces
  /// @param num_vars Number of optimization variables (the joint group's velocity DOFs)
  void initializeStorage(int num_barriers, int num_vars);

  /// @brief Get the number of barrier constraints this barrier produces
  /// @param context The context (unused; the row count is fixed at construction).
  /// @return Number of barrier constraint rows
  virtual int getNumBarriers(const SceneContext& context) const = 0;

  /// @brief Compute the barrier function values h(q)
  /// @param context The context supplying the configuration and the collision scratch to write.
  /// @note Barrier values h(q) >= 0 indicate safety; h(q) < 0 indicates violation
  /// @return void on success, error message on failure
  virtual tl::expected<void, std::string> computeBarrier(const SceneContext& context) = 0;

  /// @brief Compute the barrier Jacobian J_h = dh/dq
  /// @param context The context supplying the configuration and the kinematics scratch to write.
  /// @return void on success, error message on failure
  virtual tl::expected<void, std::string> computeJacobian(const SceneContext& context) = 0;

  /// @brief Compute safe displacement for regularization
  ///
  /// Subclasses can override to provide a non-zero safe displacement that
  /// the robot will be encouraged to move toward when near constraint boundaries.
  ///
  /// @param context The context supplying the configuration.
  /// @return Safe displacement vector (num_variables), default is zero
  virtual Eigen::VectorXd computeSafeDisplacement(const SceneContext& context) const;

  /// @brief Format the QP inequality constraints from already-computed barrier values/Jacobian.
  ///
  /// Produces: G_b * delta_q <= b_b
  /// Where:
  ///   G_b = -J_h / dt
  ///   b_b = γ·(h - m) / (1 + |h - m|)  (saturating class-K function, m = safety_margin)
  ///
  /// @pre computeBarrier() and computeJacobian() must have been called first.
  /// @param G Output constraint matrix (pre-sized view: num_barriers x num_variables)
  /// @param b Output constraint upper bound vector (pre-sized view: num_barriers)
  void formatQpInequalities(Eigen::Ref<Eigen::MatrixXd> G, Eigen::Ref<Eigen::VectorXd> b) const;

  /// @brief Format the QP objective contribution from already-computed barrier Jacobian.
  ///
  /// Computes: (safe_displacement_gain / (2·‖J_h‖²)) · ‖δq - δq_safe‖²
  ///
  /// @pre computeBarrier() and computeJacobian() must have been called first.
  /// @param context The context (passed to computeSafeDisplacement).
  /// @param H Output Hessian matrix contribution (num_variables x num_variables)
  /// @param c Output gradient vector contribution (num_variables)
  void formatQpObjective(const SceneContext& context, Eigen::Ref<Eigen::MatrixXd> H,
                         Eigen::Ref<Eigen::VectorXd> c) const;

  /// @brief Calls computeBarrier(), computeJacobian(), then formatQpInequalities().
  tl::expected<void, std::string> computeQpInequalities(const SceneContext& context,
                                                        Eigen::Ref<Eigen::MatrixXd> G,
                                                        Eigen::Ref<Eigen::VectorXd> b);

  /// @brief Calls computeBarrier(), computeJacobian(), then formatQpObjective().
  tl::expected<void, std::string> computeQpObjective(const SceneContext& context,
                                                     Eigen::Ref<Eigen::MatrixXd> H,
                                                     Eigen::Ref<Eigen::VectorXd> c);

  /// @brief Evaluate the minimum barrier value at a candidate configuration using FK.
  ///
  /// Computes the actual barrier value at a candidate configuration q, independent of the
  /// linearized constraint used in the QP. Used by Oink::enforceBarriers() to detect
  /// linearization errors.
  ///
  /// @param model Pinocchio model
  /// @param data Pinocchio data (will be modified by FK computation)
  /// @param q Candidate joint configuration to evaluate
  /// @return Expected containing minimum barrier value across all barrier constraints,
  ///         or infinity if this barrier type does not support configuration evaluation.
  ///         Returns error message if evaluation fails (e.g., frame not found).
  virtual tl::expected<double, std::string> evaluateAtConfiguration(const pinocchio::Model& model,
                                                                    pinocchio::Data& data,
                                                                    const Eigen::VectorXd& q) const;

  virtual ~Barrier() = default;

  const double gain;                    ///< Barrier gain (gamma)
  const double dt;                      ///< Timestep
  const double safe_displacement_gain;  ///< Gain for safe displacement regularization
  const double safety_margin;           ///< Conservative margin for hard constraints
  int num_variables = 0;

  /// Pre-allocated containers
  Eigen::VectorXd barrier_values;      ///< h(q) values (num_barriers)
  Eigen::MatrixXd jacobian_container;  ///< J_h matrix (num_barriers x num_variables)
};

/// @brief Oink - Optimal Inverse Kinematics solver
///
/// @par Thread safety
/// An Oink is single-threaded by construction: it owns the QP solver plus a large amount of
/// pre-allocated scratch that every solveIk() call writes. To solve on several threads, give each
/// thread its own Oink (and its own tasks, constraints, and barriers). They may share one Scene:
/// each Oink owns a SceneContext, and all task / barrier evaluation runs against that, so no two
/// solvers touch the same kinematics or collision scratch.
struct Oink {
  /// @brief Constructs an Oink solver for a named joint group.
  ///
  /// Resolves the group to its velocity indices and sizes all internal matrices
  /// to the group's velocity DOF count, which can be much smaller than model.nv
  /// when planning for a subset of joints.
  ///
  /// @param scene The scene used to resolve the group at construction time.
  /// @param group_name Joint group name. Pass an empty string for the full robot.
  /// @throws std::runtime_error if group_name is not found in the scene.
  Oink(const Scene& scene, const std::string& group_name);

  /// @brief Constructs an Oink solver for a named joint group with custom solver settings.
  ///
  /// @param scene The scene used to resolve the group at construction time.
  /// @param group_name Joint group name. Pass an empty string for the full robot.
  /// @param custom_settings Custom QP solver settings.
  /// @throws std::runtime_error if group_name is not found in the scene.
  Oink(const Scene& scene, const std::string& group_name, const OinkSettings& custom_settings);

  /// @brief Constructs an Oink solver for the full robot (all joints).
  ///
  /// Equivalent to Oink(scene, "").
  explicit Oink(const Scene& scene) : Oink(scene, "") {}

  /// @brief Constructs an Oink solver for the full robot with custom solver settings.
  ///
  /// Equivalent to Oink(scene, "", custom_settings).
  Oink(const Scene& scene, const OinkSettings& custom_settings)
      : Oink(scene, "", custom_settings) {}

  ~Oink();

  /// @brief Solve inverse kinematics for tasks only.
  /// @details Overload of the full solveIk() below, with no constraints or barriers.
  /// @param scene The scene; the solve runs at its current joint positions
  /// @param tasks Vector of weighted tasks to optimize for
  /// @param delta_q Pre-allocated output buffer for configuration displacement
  /// @param regularization Tikhonov regularization weight (default: 1e-12)
  tl::expected<void, std::string>
  solveIk(const Scene& scene, const std::vector<std::shared_ptr<Task>>& tasks,
          Eigen::Ref<Eigen::VectorXd, 0, Eigen::InnerStride<Eigen::Dynamic>> delta_q,
          double regularization = 1e-12);

  /// @brief Solve inverse kinematics for tasks with constraints.
  /// @details Overload of the full solveIk() below, with no barriers.
  /// @param scene The scene; the solve runs at its current joint positions
  /// @param tasks Vector of weighted tasks to optimize for
  /// @param constraints Vector of constraints to satisfy
  /// @param delta_q Pre-allocated output buffer for configuration displacement
  /// @param regularization Tikhonov regularization weight (default: 1e-12)
  tl::expected<void, std::string>
  solveIk(const Scene& scene, const std::vector<std::shared_ptr<Task>>& tasks,
          const std::vector<std::shared_ptr<Constraints>>& constraints,
          Eigen::Ref<Eigen::VectorXd, 0, Eigen::InnerStride<Eigen::Dynamic>> delta_q,
          double regularization = 1e-12);

  /// @brief Solve inverse kinematics for tasks with barriers.
  /// @details Overload of the full solveIk() below, with no constraints.
  /// @param scene The scene; the solve runs at its current joint positions
  /// @param tasks Vector of weighted tasks to optimize for
  /// @param barriers Vector of barrier functions for safety constraints
  /// @param delta_q Pre-allocated output buffer for configuration displacement
  /// @param regularization Tikhonov regularization weight (default: 1e-12)
  tl::expected<void, std::string>
  solveIk(const Scene& scene, const std::vector<std::shared_ptr<Task>>& tasks,
          const std::vector<std::shared_ptr<Barrier>>& barriers,
          Eigen::Ref<Eigen::VectorXd, 0, Eigen::InnerStride<Eigen::Dynamic>> delta_q,
          double regularization = 1e-12);

  /// @brief Solve inverse kinematics for tasks with constraints and barriers.
  ///
  /// Solves one QP per task priority level, highest first, each restricted to the nullspace of the
  /// levels above, to compute the joint displacement that minimizes weighted task errors while
  /// satisfying all constraints and barrier functions.
  ///
  /// @param scene The scene; the solve runs at its current joint positions
  /// @param tasks Vector of weighted tasks to optimize for
  /// @param constraints Vector of constraints to satisfy
  /// @param barriers Vector of barrier functions for safety constraints
  /// @param delta_q Pre-allocated output buffer for configuration displacement. Must be sized to
  ///                num_variables (velocity space dimension); any other size is an error.
  ///                Eigen::Ref allows zero-copy access from Python numpy arrays.
  /// @param regularization Tikhonov regularization weight added to the Hessian diagonal, which
  ///                keeps the Hessian strictly positive definite. Higher values may reduce task
  ///                tracking accuracy.
  /// @return void on success, error message on failure
  tl::expected<void, std::string>
  solveIk(const Scene& scene, const std::vector<std::shared_ptr<Task>>& tasks,
          const std::vector<std::shared_ptr<Constraints>>& constraints,
          const std::vector<std::shared_ptr<Barrier>>& barriers,
          Eigen::Ref<Eigen::VectorXd, 0, Eigen::InnerStride<Eigen::Dynamic>> delta_q,
          double regularization = 1e-12);

  /// @brief Solve inverse kinematics at an explicitly supplied configuration.
  ///
  /// This is the primary entry point; the overloads above call it with the scene's current joint
  /// positions. Prefer it whenever more than one solver is running: passing `q` directly means
  /// the configuration never travels through the shared Scene, so two threads cannot overwrite
  /// each other's notion of "current".
  ///
  /// `q` is copied into this solver's own SceneContext, which every task, constraint, and barrier
  /// reads and whose Pinocchio data they write.
  ///
  /// @param q The configuration to solve at (size model.nq)
  /// @param tasks Vector of weighted tasks to optimize for
  /// @param constraints Vector of constraints to satisfy
  /// @param barriers Vector of barrier functions for safety constraints
  /// @param delta_q Pre-allocated output buffer for configuration displacement
  /// @param regularization Tikhonov regularization weight
  /// @return void on success, error message on failure
  tl::expected<void, std::string>
  solveIk(const Eigen::VectorXd& q, const std::vector<std::shared_ptr<Task>>& tasks,
          const std::vector<std::shared_ptr<Constraints>>& constraints,
          const std::vector<std::shared_ptr<Barrier>>& barriers,
          Eigen::Ref<Eigen::VectorXd, 0, Eigen::InnerStride<Eigen::Dynamic>> delta_q,
          double regularization = 1e-12);

  /// @brief Iterates solveIk() from `q_start` until every goal task is reached.
  /// @details Repeats solveIk -> integrate -> clamp until every goal task is within its own
  /// tolerance (Task::normalizedError), every constraint violation is within tolerance, and every
  /// barrier is non-negative at the result. When the error stops improving short of that, it
  /// restarts from IterativeSolveOptions::restart_sampler, or by default from `q_start` with the
  /// joints of the group randomized; hard constraints such as
  /// RelativePoseConstraint pull the random seed back onto their manifold as the iteration
  /// proceeds. Collision avoidance is opt-in through a SelfCollisionBarrier. The restarts are drawn
  /// from the RNG seeded by setRngSeed().
  /// @param q_start The configuration to start from (size model.nq).
  /// @param goal_tasks The tasks whose targets must be reached.
  /// @param extra_tasks Tasks solved alongside the goals but not required to converge (e.g. a
  ///        nullspace ConfigurationTask).
  /// @param constraints Constraints applied at every step and checked at the solution.
  /// @param barriers Barriers applied at every step and checked at the solution.
  /// @param options Iteration, tolerance, and restart options.
  /// @return The configuration reaching the goals (size model.nq), else an error message.
  tl::expected<Eigen::VectorXd, std::string>
  solveIterativeIk(const Eigen::VectorXd& q_start,
                   const std::vector<std::shared_ptr<Task>>& goal_tasks,
                   const std::vector<std::shared_ptr<Task>>& extra_tasks,
                   const std::vector<std::shared_ptr<Constraints>>& constraints,
                   const std::vector<std::shared_ptr<Barrier>>& barriers,
                   const IterativeSolveOptions& options = {});

  /// @brief Validate delta_q against barriers using forward kinematics.
  ///
  /// Post-solve safety check that evaluates the actual barrier values at the candidate
  /// configuration (q + delta_q). It backs up the QP's linearized CBF constraint where that has
  /// significant error (e.g., large jumps, near-boundary configurations): the constraint uses the
  /// first-order approximation h(q + δq) ≈ h(q) + J_h · δq, whose error is O(||δq||²).
  ///
  /// Enforcement is per-barrier rather than global. For each barrier that would be violated
  /// at the candidate configuration, only the joints that affect that barrier (its nonzero
  /// Jacobian columns) are zeroed, so an unrelated kinematic chain, e.g., the other arm in a
  /// dual-arm setup, is not frozen just because one frame left its bound.
  /// A step that is still violated but strictly reduces the violation is allowed, so a frame
  /// that started outside its bound can recover instead of deadlocking.
  ///
  /// @param scene The scene; the check runs at its current joint positions
  /// @param barriers Vector of barrier functions to check
  /// @param delta_q Full-model configuration displacement to validate (size model.nv). Modified
  ///                in place: the joints of each violated, non-recovering barrier are set to zero.
  /// @param tolerance Tolerance for barrier violation detection. A barrier is considered
  ///                  violated if h(q + delta_q) < -tolerance. Default is 0.0.
  /// @return void on success, error message if barrier evaluation fails
  ///
  /// @note Only barriers that implement evaluateAtConfiguration() are checked.
  ///       Barriers returning infinity are assumed safe.
  tl::expected<void, std::string>
  enforceBarriers(const Scene& scene, const std::vector<std::shared_ptr<Barrier>>& barriers,
                  Eigen::Ref<Eigen::VectorXd, 0, Eigen::InnerStride<Eigen::Dynamic>> delta_q,
                  double tolerance = 0.0);

  /// @brief Validate delta_q against barriers at an explicitly supplied configuration.
  /// @details As with solveIk, this is the primary entry point and the overload above forwards to
  /// it with the scene's current joint positions.
  tl::expected<void, std::string>
  enforceBarriers(const Eigen::VectorXd& q, const std::vector<std::shared_ptr<Barrier>>& barriers,
                  Eigen::Ref<Eigen::VectorXd, 0, Eigen::InnerStride<Eigen::Dynamic>> delta_q,
                  double tolerance = 0.0);

  /// @brief The solver's private scratch (Data + GeometryData + broadphase + configuration).
  /// @details Tasks, constraints, and barriers evaluate against this context, so a single snapshot
  /// of the scene's collision geometry is reused across the whole solve and no two solvers share
  /// kinematics scratch. It is snapshotted from the scene at construction; if the scene's collision
  /// geometry changes, call refreshContext() (the context does not auto-sync, and will report the
  /// mismatch rather than answer against geometry it was not sized for).
  const SceneContext& getContext() const { return *context_; }

  /// @brief Sets the seed for the random number generator (RNG) for random restarts.
  /// @param seed The seed to set.
  void setRngSeed(unsigned int seed) { context_->setRngSeed(seed); }

  /// @brief Re-snapshots the solver's context from the scene it was built from, picking up that
  /// scene's current collision geometry.
  /// @details Call this after adding or removing geometry, or changing collision pairs, instead of
  /// rebuilding the solver. Tasks, constraints, and barriers attached to this solver resolve the
  /// context through the solver on each use, so they follow the new one; any that additionally
  /// size buffers from the collision geometry re-derive them on their next evaluation.
  /// @note The previous context is destroyed, so nothing may hold a reference to it across this
  /// call. Not safe to call while another thread is solving on this Oink.
  void refreshContext();

  /// @brief Mutable access to the solver's context, for posing it at a configuration.
  /// @details solveIk() does this itself. Use this only to drive the pieces of a solve by hand
  /// (evaluating a single task or barrier at a chosen configuration, as the tests do).
  SceneContext& getContext() { return *context_; }

private:
  /// @brief Compute `task`'s Jacobian and error, and add its contribution to a QP objective.
  /// @param context The context supplying the configuration and the scratch.
  /// @param task The task to add to the QP objective.
  /// @param H_out Hessian the task's JᵀJ (plus its damping) is added to.
  /// @param c_out Gradient the task's Jᵀe term is added to.
  /// @return void if successful, else an error message describing the failure.
  tl::expected<void, std::string> addTaskContribution(const SceneContext& context, Task* task,
                                                      Eigen::MatrixXd& H_out,
                                                      Eigen::VectorXd& c_out);

public:
  // Per-priority-level state. ProxQP fixes the problem dimensions at construction, so each level
  // keeps its own solver, rebuilt only when its (variables, rows) change. The scratch holds the
  // nullspace basis Z entering the level, its QP in z (δq = δq_{k-1} + Z·z) with warm start, the
  // stacked weighted Jacobian W·J of its tasks, and the δq it produced on the previous solve.
  // Sizes are stable across solves, so the steady state allocates nothing.
  struct Level {
    detail::QpSolverPtr solver;
    std::pair<int, int> dims{-1, -1};
    Eigen::MatrixXd basis, H, HZ, A, jacobian, JZ, gram;
    Eigen::VectorXd c, offset, lower, upper, z, guess, solution;
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig;
  };
  std::vector<Level> levels;
  OinkSettings settings;

  // Problem dimensions
  int num_variables;

  /// @brief Names of the joints in the joint group.
  std::vector<std::string> joint_names;

  /// @brief Position indices of the joint group (used to scatter group q into model.nq space).
  Eigen::VectorXi q_indices;

  /// @brief Velocity indices of the joint group (used to scatter delta_q back into model.nv space).
  Eigen::VectorXi v_indices;

  // Pre-allocated QP objective of the current priority level, and the regularization and barrier
  // terms shared by all levels.
  Eigen::MatrixXd H;
  Eigen::VectorXd c;
  Eigen::MatrixXd H_base;
  Eigen::VectorXd c_base;

  // Pre-allocated constraint matrices
  Eigen::MatrixXd constraint_workspace_A;
  Eigen::VectorXd constraint_workspace_lower;
  Eigen::VectorXd constraint_workspace_upper;
  std::vector<int> constraint_sizes;
  int last_constraint_rows = -1;  // -1 indicates uninitialized

  // Pre-allocated barrier workspace sizes
  std::vector<int> barrier_sizes;
  int last_barrier_rows = 0;

  // Pre-allocated barrier regularization workspace
  Eigen::MatrixXd barrier_H_contribution;
  Eigen::VectorXd barrier_c_contribution;

  // Nullspace cascade scratch: the previous level's solution and the soft nullspace penalty,
  // Σ ρ·JᵀJ of the levels solved so far and the matching -ρ·JᵀJ·Δq* linear terms.
  Eigen::VectorXd previous_delta_q;
  Eigen::MatrixXd nullspace_penalty_H;
  Eigen::VectorXd nullspace_penalty_c;

  // Selective singularity damping scratch for addTaskContribution(): the eigensolver and V·D.
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> task_eig;
  Eigen::MatrixXd task_VD;

  // Pre-allocated, priority-sorted view into the tasks passed to solveIk. Reusing this buffer
  // avoids heap traffic on the hot path; capacity persists across calls.
  std::vector<Task*> sorted_tasks;

  // Pinocchio Data buffer used by enforceBarriers() for FK at the candidate configuration.
  // Allocated once at construction so the per-solve barrier-feasibility check does not
  // create a fresh Data (which is sized for the entire model) on every call.
  pinocchio::Data enforce_barriers_data;

  // Shared collision context, snapshotted from the construction scene.
  std::unique_ptr<SceneContext> context_;
};
}  // namespace roboplan
