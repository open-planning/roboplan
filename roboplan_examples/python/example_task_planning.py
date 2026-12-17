#!/usr/bin/env python3
"""
Plan a rearrangement task over hypothetical scenes before moving at all.

The task is a sequence of stages (pick, place, move), each with alternatives such as the grasp
yaw. A stage plans from the world its predecessor would leave behind, which is a clone of the
scene with the objects moved or attached. Every (state, alternative) pair is planned on a thread
pool, the states an alternative leads to are merged into one, and the cheapest chain through the
resulting lattice is the task plan.

Here the red object is carried to the other table, and the green one then goes where the red one
was, which is only free in the hypothetical world where the red one has already left.
"""

import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field

import coal
import numpy as np
import pinocchio as pin
import tyro
import xacro
from common import ObstacleConfig, get_model_data
from common import _set_viz_parent as set_viz_parent

from roboplan.core import (
    CartesianConfiguration,
    JointConfiguration,
    JointPath,
    JointTrajectory,
    PathShortcutter,
    PathShortcuttingOptions,
    Scene,
    SceneContext,
    hasCollisionsAlongPath,
    loadJointLimitsConfig,
    loadUrdfSceneDescriptionFromXml,
)
from roboplan.example_models import get_package_share_dir
from roboplan.rrt import RRT, RRTOptions
from roboplan.simple_ik import SimpleIk, SimpleIkOptions
from roboplan.toppra import PathParameterizerTOPPRA, TOPPRAOptions

MODEL_NAME = "ur5"
GRASP_FRAME = "tool0"
GRIPPER_LINKS = ["wrist_3_link"]

OBJECT_SIZE = (0.04, 0.04, 0.2)
TOOL0_T_OBJECT = pin.SE3(np.eye(3), np.array([0.0, 0.0, 0.12])).homogeneous

# The objects' cross-section is square, so they can be grasped and placed at any quarter turn.
YAWS = [0.0, np.pi / 2, np.pi, 3 * np.pi / 2]

TABLE_SIZE = (0.2, 0.36, 0.2)
TABLE_XYS = [(0.45, -0.4), (0.45, 0.4)]
DIVIDER_SIZE = (0.3, 0.02, 0.4)

APPROACH_DISTANCE = 0.1
COLLISION_CHECK_STEP_SIZE = 0.02
TRAJ_DT = 0.01
IK_DISTINCT_TOLERANCE = 0.1


def object_pose(table: int, slot_y: float) -> np.ndarray:
    """Returns the world pose of an object resting on a table, gripper-down."""
    x, y = TABLE_XYS[table]
    z = TABLE_SIZE[2] + OBJECT_SIZE[2] / 2.0 + 0.002
    return pin.SE3(
        pin.utils.rotate("x", np.pi), np.array([x, y + slot_y, z])
    ).homogeneous


@dataclass
class Motion:
    """A trajectory, and what happens to an object once it has been executed."""

    trajectory: JointTrajectory
    attach: str | None = None
    detach: str | None = None


@dataclass
class State:
    """A hypothetical world. Nothing changes its scene once the state has been built."""

    scene: Scene
    q: np.ndarray
    cost: float = 0.0
    parent: "State | None" = None
    motions: list[Motion] = field(default_factory=list)


class Planner:
    """Plans single motions in one hypothetical scene. Each thread builds its own."""

    def __init__(
        self, scene: Scene, group_name: str, seed: int, max_planning_time: float
    ):
        self.scene = scene
        self.group_name = group_name
        self.q_indices = scene.getJointGroupInfo(group_name).q_indices
        self.joint_names = scene.getJointGroupInfo(group_name).joint_names
        self.context = SceneContext(scene)
        self.context.setRngSeed(seed)
        self.ik = SimpleIk(
            scene, SimpleIkOptions(group_name=group_name, max_time=0.05, max_restarts=5)
        )
        self.ik.setRngSeed(seed)
        self.rrt = RRT(
            scene,
            RRTOptions(
                group_name=group_name,
                collision_check_step_size=COLLISION_CHECK_STEP_SIZE,
                max_planning_time=max_planning_time,
                rrt_connect=True,
            ),
        )
        self.rrt.setRngSeed(seed)
        self.shortcutter = PathShortcutter(
            scene,
            PathShortcuttingOptions(
                group_name=group_name, max_step_size=COLLISION_CHECK_STEP_SIZE
            ),
        )
        self.toppra = PathParameterizerTOPPRA(scene, group_name)

    def solve_ik(
        self, world_T_tool: np.ndarray, q_seed: np.ndarray, q_reference: np.ndarray
    ) -> np.ndarray | None:
        """Returns the full collision-free configuration reaching a tool pose, if there is one."""
        goal = CartesianConfiguration("", GRASP_FRAME, world_T_tool)
        start, solution = JointConfiguration(), JointConfiguration()
        start.positions = q_seed[self.q_indices]
        if not self.ik.solveIk(goal, start, solution, q_reference):
            return None
        q = q_reference.copy()
        q[self.q_indices] = solution.positions
        return q

    def connect(
        self, q_start: np.ndarray, q_goal: np.ndarray, num_plans: int
    ) -> JointTrajectory | None:
        """Plans collision-free trajectories between two configurations, keeping the shortest."""
        start, goal = JointConfiguration(), JointConfiguration()
        start.positions = q_start[self.q_indices]
        goal.positions = q_goal[self.q_indices]
        best = None
        for _ in range(num_plans):
            try:
                path = self.rrt.plan(start, goal, [], q_start)
                path = self.shortcutter.shortcut(path, [], q_start)
                trajectory = self.toppra.generate(
                    path, TOPPRAOptions(dt=TRAJ_DT), q_start
                )
            except RuntimeError:
                continue
            if best is None or trajectory.times[-1] < best.times[-1]:
                best = trajectory
        return best

    def straight(
        self, q_start: np.ndarray, q_goal: np.ndarray
    ) -> JointTrajectory | None:
        """Moves in a straight joint-space line, if it is free."""
        if hasCollisionsAlongPath(
            self.context, q_start, q_goal, COLLISION_CHECK_STEP_SIZE / 4.0
        ):
            return None
        path = JointPath()
        path.joint_names = self.joint_names
        path.positions = [q_start[self.q_indices], q_goal[self.q_indices]]
        return self.toppra.generate(path, TOPPRAOptions(dt=TRAJ_DT), q_start)


@dataclass
class Stage:
    """
    One step of the task. `kind` is "pick", "place", or "move". Picking and placing have one
    alternative per yaw of the gripper about the object.
    """

    name: str
    kind: str
    object_name: str = ""
    world_T_object: np.ndarray | None = None
    q_goal: np.ndarray | None = None

    def alternatives(self) -> list[int]:
        return [0] if self.kind == "move" else list(range(len(YAWS)))

    def expand(
        self,
        state: State,
        alternative: int,
        seed: int,
        max_planning_time: float,
        num_ik_samples: int,
        num_plan_samples: int,
    ) -> list[State]:
        """Plans this stage from a state. Returns the states it leads to, one per IK solution."""
        planner = Planner(state.scene, "arm", seed, max_planning_time)
        if self.kind == "move":
            trajectory = planner.connect(state.q, self.q_goal, num_plan_samples)
            if trajectory is None:
                return []
            return [make_state(state, state.scene, self.q_goal, [Motion(trajectory)])]

        # Where the object is, or how it is held, is read from the hypothetical scene.
        turn = pin.SE3(
            pin.utils.rotate("z", YAWS[alternative]), np.zeros(3)
        ).homogeneous
        if self.kind == "pick":
            world_T_object = state.scene.getGeometryPlacement(self.object_name)
            tool_T_object = TOOL0_T_OBJECT
        else:
            world_T_object = self.world_T_object
            tool_T_object = state.scene.getGeometryPlacement(
                self.object_name, GRASP_FRAME
            )
        world_T_tool = world_T_object @ turn @ np.linalg.inv(tool_T_object)
        world_T_above = world_T_tool.copy()
        world_T_above[2, 3] += APPROACH_DISTANCE

        # The first IK solution is seeded from the stage's inputs, and the rest from random
        # configurations to find other ways of reaching the same pose.
        states, contacts = [], []
        for sample in range(num_ik_samples):
            if sample == 0:
                q_seed = state.q if self.kind == "place" else self.q_goal
            else:
                q_seed = planner.context.randomPositions()
            q_contact = planner.solve_ik(world_T_tool, q_seed, state.q)
            if q_contact is None or any(
                np.abs(q_contact - q).max() < IK_DISTINCT_TOLERANCE for q in contacts
            ):
                continue
            contacts.append(q_contact)
            q_above = planner.solve_ik(world_T_above, q_contact, state.q)
            if q_above is None:
                continue

            down = planner.straight(q_above, q_contact)
            to_above = (
                planner.connect(state.q, q_above, num_plan_samples) if down else None
            )
            if to_above is None:
                continue

            # The world after grasping or releasing is a clone, which other threads never see
            # change.
            scene = state.scene.clone()
            scene.setJointPositions(q_contact)
            if self.kind == "pick":
                scene.attachObject(self.object_name, GRASP_FRAME, GRIPPER_LINKS)
                event = Motion(down, attach=self.object_name)
            else:
                scene.detachObject(self.object_name)
                event = Motion(down, detach=self.object_name)
            scene.setJointPositions(q_above)

            up = Planner(scene, "arm", seed, max_planning_time).straight(
                q_contact, q_above
            )
            if up is not None:
                states.append(
                    make_state(
                        state, scene, q_above, [Motion(to_above), event, Motion(up)]
                    )
                )
        return states


def make_state(
    parent: State, scene: Scene, q: np.ndarray, motions: list[Motion]
) -> State:
    duration = sum(motion.trajectory.times[-1] for motion in motions)
    return State(scene, q, parent.cost + duration, parent, motions)


def plan_task(
    start: State,
    stages: list[Stage],
    num_threads: int,
    seed: int,
    max_planning_time: float,
    num_ik_samples: int,
    num_plan_samples: int,
    states_per_alternative: int,
) -> State | None:
    """Plans the stages in order, keeping the cheapest states per alternative of each stage."""
    states = [start]
    with ThreadPoolExecutor(num_threads) as pool:
        for stage in stages:
            jobs = [(state, alt) for state in states for alt in stage.alternatives()]
            tic = time.perf_counter()
            futures = [
                pool.submit(
                    stage.expand,
                    state,
                    alt,
                    seed,
                    max_planning_time,
                    num_ik_samples,
                    num_plan_samples,
                )
                for state, alt in jobs
            ]
            results = [future.result() for future in futures]
            by_alternative: dict[int, list[State]] = {}
            for (_, alt), result in zip(jobs, results):
                by_alternative.setdefault(alt, []).extend(result)
            num_solved = sum(len(result) > 0 for result in results)
            num_found = sum(len(result) for result in results)
            states = [
                state
                for found in by_alternative.values()
                for state in sorted(found, key=lambda s: s.cost)[
                    :states_per_alternative
                ]
            ]
            print(
                f"  {stage.name:<12} {len(jobs):>3} jobs: {num_solved} solved with"
                f" {num_found} solutions in {time.perf_counter() - tic:.2f} s,"
                f" {len(states)} states kept"
            )
            if not states:
                return None
    return min(states, key=lambda state: state.cost)


def main(
    num_threads: int = 8,
    max_planning_time: float = 5.0,
    rng_seed: int = 1337,
    num_ik_samples: int = 5,
    num_plan_samples: int = 5,
    states_per_alternative: int = 1,
    visualize: bool = True,
    host: str = "localhost",
    port: str = "8000",
):
    """
    Plan a two-object rearrangement as a lattice over hypothetical scenes, then play it back.

    Parameters:
        num_threads: The number of threads planning the lattice.
        max_planning_time: The maximum time (in seconds) for each RRT search.
        rng_seed: The seed for the IK solvers' and RRT planners' random number generators.
        num_ik_samples: The number of IK solutions to try for each grasp or placement.
        num_plan_samples: The number of motion plans to try for each IK solution.
        states_per_alternative: The number of states to keep per alternative of each stage.
        visualize: Whether to play the plan back in the ViserVisualizer.
        host: The host for the ViserVisualizer.
        port: The port for the ViserVisualizer.
    """
    model_data = get_model_data()[MODEL_NAME]
    package_paths = [get_package_share_dir()]
    urdf_xml = xacro.process_file(model_data.urdf_path).toxml()
    srdf_xml = xacro.process_file(model_data.srdf_path).toxml()

    scene = Scene(
        "task_planning_scene", loadUrdfSceneDescriptionFromXml(urdf_xml, package_paths)
    )
    scene.importJointLimitsFromConfig(
        loadJointLimitsConfig(model_data.yaml_config_path)
    )
    scene.importSrdf(srdf_xml)

    grey, brown = [0.5, 0.5, 0.5, 0.5], [0.6, 0.4, 0.2, 0.8]
    red_start, green_start = object_pose(0, 0.0), object_pose(1, -0.09)
    obstacles = [
        ObstacleConfig.box(
            "ground_plane", (1.5, 1.5, 0.2), (0, 0, -0.1), grey, ["base_link"]
        ),
        ObstacleConfig.box(
            "divider",
            DIVIDER_SIZE,
            (0.45, 0.0, DIVIDER_SIZE[2] / 2.0),
            [0.0, 0.0, 1.0, 0.5],
            ["ground_plane"],
        ),
        *[
            ObstacleConfig.box(
                f"table_{i}",
                TABLE_SIZE,
                (*xy, TABLE_SIZE[2] / 2.0),
                brown,
                ["ground_plane"],
            )
            for i, xy in enumerate(TABLE_XYS)
        ],
        ObstacleConfig(
            "red",
            coal.Box(*OBJECT_SIZE),
            "universe",
            red_start,
            np.array([1.0, 0.1, 0.1, 1.0]),
        ),
        ObstacleConfig(
            "green",
            coal.Box(*OBJECT_SIZE),
            "universe",
            green_start,
            np.array([0.1, 0.8, 0.1, 1.0]),
        ),
    ]
    for obstacle in obstacles:
        obstacle.addToScene(scene)

    q_home = np.array(model_data.starting_joint_config)
    scene.setJointPositions(q_home)

    stages = [
        Stage("pick red", "pick", "red", q_goal=q_home),
        Stage("place red", "place", "red", world_T_object=object_pose(1, 0.09)),
        Stage("pick green", "pick", "green", q_goal=q_home),
        Stage("place green", "place", "green", world_T_object=red_start),
        Stage("go home", "move", q_goal=q_home),
    ]

    print(f"Planning {len(stages)} stages on {num_threads} threads:")
    tic = time.perf_counter()
    goal = plan_task(
        State(scene.clone(), q_home),
        stages,
        num_threads,
        rng_seed,
        max_planning_time,
        num_ik_samples,
        num_plan_samples,
        states_per_alternative,
    )
    if goal is None:
        raise RuntimeError("Could not plan the task.")
    chain = []
    state = goal
    while state.parent is not None:
        chain.append(state)
        state = state.parent
    motions = [motion for state in reversed(chain) for motion in state.motions]
    print(
        f"Planned {len(motions)} motions lasting {goal.cost:.1f} s"
        f" in {time.perf_counter() - tic:.2f} s. The original scene was never changed:"
        f" red is still at y = {scene.getGeometryPlacement('red')[1, 3]:.2f}."
    )
    viz = None
    if visualize:
        from pinocchio.visualize import ViserVisualizer

        model = pin.buildModelFromXML(urdf_xml, mimic=True)
        collision_model = pin.buildGeomFromUrdfString(
            model, urdf_xml, pin.GeometryType.COLLISION, package_dirs=package_paths
        )
        visual_model = pin.buildGeomFromUrdfString(
            model, urdf_xml, pin.GeometryType.VISUAL, package_dirs=package_paths
        )
        for obstacle in obstacles:
            obstacle.addToPinocchioModels(model, collision_model, visual_model)
        viz = ViserVisualizer(model, collision_model, visual_model)
        viz.initViewer(open=True, loadModel=True, host=host, port=port)
        viz.display(q_home)

    # Only now does the real scene change, one executed motion at a time.
    q_indices = scene.getJointGroupInfo("arm").q_indices
    q = q_home.copy()
    num_collisions = 0
    for motion in motions:
        for positions in motion.trajectory.positions:
            q[q_indices] = positions
            num_collisions += scene.hasCollisions(q)
            if viz:
                viz.display(q)
                time.sleep(TRAJ_DT)
        scene.setJointPositions(q)
        if motion.attach:
            scene.attachObject(motion.attach, GRASP_FRAME, GRIPPER_LINKS)
        if motion.detach:
            scene.detachObject(motion.detach)
        if viz and (motion.attach or motion.detach):
            parent = GRASP_FRAME if motion.attach else "universe"
            set_viz_parent(viz, motion.attach or motion.detach, parent, q)
            viz.display(q)
    print(
        f"Executed with {num_collisions} states in collision. Red ended at"
        f" y = {scene.getGeometryPlacement('red')[1, 3]:.2f} and green at"
        f" y = {scene.getGeometryPlacement('green')[1, 3]:.2f}."
    )
    if viz:
        input("Press Enter to exit.")


if __name__ == "__main__":
    tyro.cli(main)
