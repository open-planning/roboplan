import enum
from typing import Annotated, overload

import numpy
from numpy.typing import NDArray
import roboplan.core._core_ext


class RuckigControlInterface(enum.Enum):
    """Control interface mode for Ruckig trajectory generation."""

    Position = 0

    Velocity = 1

class RuckigSynchronization(enum.Enum):
    """Multi-DOF synchronization strategy for Ruckig trajectories."""

    Time = 0

    TimeIfNecessary = 1

    Phase = 2

class RuckigDurationDiscretization(enum.Enum):
    """Duration discretization mode for Ruckig trajectories."""

    Continuous = 0

    Discrete = 1

class RuckigStatus(enum.Enum):
    """Status returned by an online Ruckig step."""

    Working = 0

    Finished = 1

class RuckigOptions:
    """Options controlling Ruckig jerk-limited trajectory generation."""

    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, dt: float = 0.01, control_interface: RuckigControlInterface = RuckigControlInterface.Position, synchronization: RuckigSynchronization = RuckigSynchronization.Time, duration_discretization: RuckigDurationDiscretization = RuckigDurationDiscretization.Continuous, velocity_scale: float = 1.0, acceleration_scale: float = 1.0, jerk_scale: float = 1.0, minimum_duration: float | None = None, max_velocity: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | None = None, max_acceleration: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | None = None, max_jerk: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | None = None, check_position_limits: bool = True, check_collisions: bool = False) -> None: ...

    @property
    def dt(self) -> float:
        """Sample or control cycle time, in seconds. Must be strictly positive."""

    @dt.setter
    def dt(self, arg: float, /) -> None: ...

    @property
    def control_interface(self) -> RuckigControlInterface:
        """Control interface mode (Position or Velocity)."""

    @control_interface.setter
    def control_interface(self, arg: RuckigControlInterface, /) -> None: ...

    @property
    def synchronization(self) -> RuckigSynchronization:
        """Multi-DOF synchronization strategy."""

    @synchronization.setter
    def synchronization(self, arg: RuckigSynchronization, /) -> None: ...

    @property
    def duration_discretization(self) -> RuckigDurationDiscretization:
        """Trajectory duration discretization mode."""

    @duration_discretization.setter
    def duration_discretization(self, arg: RuckigDurationDiscretization, /) -> None: ...

    @property
    def velocity_scale(self) -> float:
        """Scaling factor in (0, 1] applied to velocity limits."""

    @velocity_scale.setter
    def velocity_scale(self, arg: float, /) -> None: ...

    @property
    def acceleration_scale(self) -> float:
        """Scaling factor in (0, 1] applied to acceleration limits."""

    @acceleration_scale.setter
    def acceleration_scale(self, arg: float, /) -> None: ...

    @property
    def jerk_scale(self) -> float:
        """Scaling factor in (0, 1] applied to jerk limits."""

    @jerk_scale.setter
    def jerk_scale(self, arg: float, /) -> None: ...

    @property
    def minimum_duration(self) -> float | None:
        """Optional minimum trajectory duration, in seconds."""

    @minimum_duration.setter
    def minimum_duration(self, arg: float | None, /) -> None: ...

    @property
    def max_velocity(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | None:
        """Optional per-DOF maximum velocity override."""

    @max_velocity.setter
    def max_velocity(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | None, /) -> None: ...

    @property
    def max_acceleration(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | None:
        """Optional per-DOF maximum acceleration override."""

    @max_acceleration.setter
    def max_acceleration(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | None, /) -> None: ...

    @property
    def max_jerk(self) -> Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | None:
        """Optional per-DOF maximum jerk override."""

    @max_jerk.setter
    def max_jerk(self, arg: Annotated[NDArray[numpy.float64], dict(shape=(None,), order='C')] | None, /) -> None: ...

    @property
    def check_position_limits(self) -> bool:
        """Whether to check analytical position extrema against Scene limits."""

    @check_position_limits.setter
    def check_position_limits(self, arg: bool, /) -> None: ...

    @property
    def check_collisions(self) -> bool:
        """Whether to collision check sampled states during offline generate()."""

    @check_collisions.setter
    def check_collisions(self, arg: bool, /) -> None: ...

    def validate(self) -> None:
        """Validates option values, raising RuntimeError if invalid."""

class RuckigStepResult:
    """Result of a single online TrajectoryGeneratorRuckig.update() step."""

    def __init__(self) -> None: ...

    @property
    def status(self) -> RuckigStatus:
        """Current status (Working or Finished)."""

    @status.setter
    def status(self, arg: RuckigStatus, /) -> None: ...

    @property
    def state(self) -> roboplan.core._core_ext.JointConfiguration:
        """Next commanded joint state."""

    @state.setter
    def state(self, arg: roboplan.core._core_ext.JointConfiguration, /) -> None: ...

    @property
    def time(self) -> float:
        """Elapsed time on the active trajectory, in seconds."""

    @time.setter
    def time(self, arg: float, /) -> None: ...

    @property
    def duration(self) -> float:
        """Total duration of the active trajectory, in seconds."""

    @duration.setter
    def duration(self, arg: float, /) -> None: ...

    @property
    def new_calculation(self) -> bool:
        """True if a new trajectory was calculated during this update step."""

    @new_calculation.setter
    def new_calculation(self, arg: bool, /) -> None: ...

class TrajectoryGeneratorRuckig:
    """Jerk-limited online and offline trajectory generator wrapping Ruckig."""

    def __init__(self, scene: roboplan.core._core_ext.Scene, group_name: str = '', options: RuckigOptions = ...) -> None: ...

    def setOptions(self, options: RuckigOptions) -> None:
        """Updates the active options and resets the online update state."""

    def getOptions(self) -> RuckigOptions:
        """Returns the currently configured options."""

    def reset(self) -> None:
        """
        Resets the online update state, forcing a fresh calculation on the next update().
        """

    def getJointNames(self) -> list[str]:
        """Returns the actuated joint names handled by this generator."""

    def getDofs(self) -> int:
        """
        Returns the number of velocity degrees of freedom handled by this generator.
        """

    def generate(self, start: roboplan.core._core_ext.JointConfiguration, target: roboplan.core._core_ext.JointConfiguration, options: RuckigOptions | None = None) -> roboplan.core._core_ext.JointTrajectory:
        """Generates an offline jerk-limited trajectory from start to target."""

    def update(self, current: roboplan.core._core_ext.JointConfiguration, target: roboplan.core._core_ext.JointConfiguration) -> RuckigStepResult:
        """Computes the next online step of duration options.dt toward target."""
