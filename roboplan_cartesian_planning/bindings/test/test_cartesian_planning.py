"""
Unit tests for the Cartesian path planner in RoboPlan.
"""

import numpy as np
import pytest
import xacro

from roboplan.cartesian_planning import CartesianPathPlanner, CartesianPlannerOptions
from roboplan.core import (
    CartesianPath,
    JointConfiguration,
    Scene,
    loadJointLimitsConfig,
    loadUrdfSceneDescriptionFromXml,
)
from roboplan.example_models import get_package_models_dir, get_package_share_dir

GROUP = "fr3_arm"
BASE = "fr3_link0"
TIP = "fr3_hand"
POSITION_TOLERANCE = 1e-3


@pytest.fixture
def fr3_scene() -> Scene:
    models_dir = get_package_models_dir() / "franka_robot_model"
    description = loadUrdfSceneDescriptionFromXml(
        xacro.process_file(models_dir / "fr3.urdf").toxml(), [get_package_share_dir()]
    )
    scene = Scene("fr3", description)
    scene.importJointLimitsFromConfig(
        loadJointLimitsConfig(models_dir / "fr3_config.yaml")
    )
    scene.importSrdf(xacro.process_file(models_dir / "fr3.srdf").toxml())
    return scene


def test_line_near_wrist_singularity_stays_on_line(fr3_scene: Scene) -> None:
    # Joint 6 starts 0.17 rad from pi, where the axes of joints 5 and 7 line up. Iterating past
    # the tolerance on each sample used to let the arm swing far in joint space here, so the
    # interpolated trajectory left the commanded line by several times the position tolerance.
    q_start = np.array(
        [0.572612, 0.076002, 0.278222, -1.772891, 0.287057, 3.314966, 0.708104]
    )
    q_full = fr3_scene.toFullJointPositions(GROUP, q_start)
    start = fr3_scene.forwardKinematics(q_full, TIP, BASE)
    goal = start.copy()
    goal[:3, 3] += [-0.107879, 0.03197, -0.024435]  # 0.116 m, orientation unchanged

    options = CartesianPlannerOptions(
        group_name=GROUP, dt=0.01, position_tolerance=POSITION_TOLERANCE
    )
    planner = CartesianPathPlanner(fr3_scene, options)
    trajectory = planner.plan(
        CartesianPath([BASE], [TIP], [[start, goal]]),
        JointConfiguration(fr3_scene.getJointNames(), q_full),
    )

    line = (goal[:3, 3] - start[:3, 3]) / np.linalg.norm(goal[:3, 3] - start[:3, 3])
    for q in trajectory.positions:
        tip = fr3_scene.forwardKinematics(
            fr3_scene.toFullJointPositions(GROUP, q), TIP, BASE
        )
        offset = tip[:3, 3] - start[:3, 3]
        assert (
            np.linalg.norm(offset - np.dot(offset, line) * line)
            <= 2.0 * POSITION_TOLERANCE
        )
