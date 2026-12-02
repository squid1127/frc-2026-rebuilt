"""Top-level robot configuration dataclasses."""

from dataclasses import dataclass

from .subsystems.swerve import SwerveConfig


@dataclass(frozen=True, slots=True)
class RobotConfig:
    """Configuration for all robot subsystems.

    Attributes:
        driver_controller: Index for the driver's controller
        swerve: Configuration for the swerve subsystem
    """

    driver_controller: int
    swerve: SwerveConfig
