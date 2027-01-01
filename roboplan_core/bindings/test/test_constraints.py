"""
Unit tests for constraints in RoboPlan.
"""

from pathlib import Path

import numpy as np
import pytest

from roboplan.core import (
    CenterOfMassConstraint,
    PoseConstraint,
    Scene,
    loadUrdfSceneDescription,
)
from roboplan.example_models import get_install_prefix


@pytest.fixture
def test_scene() -> Scene:
    share_dir = Path(get_install_prefix()) / "share"
    model_dir = share_dir / "roboplan_example_models" / "models" / "ur_robot_model"
    scene = Scene(
        "test_scene",
        loadUrdfSceneDescription(model_dir / "ur5_gripper.urdf", [share_dir]),
    )
    scene.importSrdf((model_dir / "ur5_gripper.srdf").read_text())
    return scene


def test_pose_constraint_set_transform(test_scene: Scene) -> None:
    q = np.array([0.5, -1.0, 1.0, 0.3, -0.4, 0.2])
    tform = test_scene.forwardKinematics(q, "tool0")
    constraint = PoseConstraint(test_scene, "arm", "tool0", np.zeros(6), np.zeros(6))
    assert not constraint.satisfies(q)
    constraint.tform = tform
    assert constraint.satisfies(q)


def test_center_of_mass_constraint(test_scene: Scene) -> None:
    q = np.array([0.5, -1.0, 1.0, 0.3, -0.4, 0.2])
    constraint = CenterOfMassConstraint(
        test_scene, "arm", np.full(3, -np.inf), np.full(3, np.inf)
    )
    com = constraint.computeCenterOfMass(q)
    assert com.shape == (3,)

    triangle = com[:2] + np.array([[-0.1, -0.1], [0.1, -0.1], [0.0, 0.1]])
    assert CenterOfMassConstraint(test_scene, "arm", triangle).satisfies(q)
    assert not CenterOfMassConstraint(test_scene, "arm", triangle + 0.5).satisfies(q)
