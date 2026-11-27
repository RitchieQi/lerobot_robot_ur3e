from dataclasses import dataclass, field

from lerobot.cameras import CameraConfig
from lerobot.robots.config import RobotConfig

from .joints import merge_joint_dict


def _default_limits_deg() -> dict[str, list[float]]:
    return {
        "base": [-180.0, 180.0],
        "shoulder": [-180.0, 0.0],  # upper arm stays above the mounting plane
        "elbow": [-160.0, 160.0],
        "wrist_1": [-270.0, 90.0],
        "wrist_2": [-180.0, 180.0],
        "wrist_3": [-360.0, 360.0],
    }


@dataclass
class UR3eArmConfig:
    robot_ip: str = "192.168.1.102"

    dry_run: bool = False
    joint_limits_deg: dict[str, list[float]] = field(default_factory=_default_limits_deg)

    servo_rate_hz: float = 500.0  # e-series RTDE runs at 500 Hz; drop to 125 if you see loop overruns
    max_joint_speed_dps: float = 90.0  # tracking speed cap (infinity-norm, deg/s)
    max_joint_acc_dps2: float = 400.0  # deg/s^2
    catchup_threshold_deg: float = 10.0
    catchup_speed_dps: float = 20.0
    servo_lookahead_time: float = 0.1  # servoJ smoothing, 0.03..0.2 s
    servo_gain: float = 300.0  # servoJ proportional gain, 100..2000

    use_gripper: bool = True
    gripper_port: int = 63352
    gripper_speed: int = 255  # 0..255
    gripper_force: int = 100  # 0..255
    gripper_deadband: int = 3  # in 0..255 ticks; avoids flooding the socket with tiny moves
    gripper_rate_hz: float = 30.0
    activate_gripper: bool = True  # activate on connect if not active (fingers will cycle once)

    cameras: dict[str, CameraConfig] = field(default_factory=dict)

    def __post_init__(self):
        self.joint_limits_deg = merge_joint_dict(
            _default_limits_deg(), self.joint_limits_deg, "joint_limits_deg"
        )
        for j, (lo, hi) in self.joint_limits_deg.items():
            if lo >= hi:
                raise ValueError(f"joint_limits_deg[{j}] must be [min, max] with min < max, got {[lo, hi]}")

@RobotConfig.register_subclass("ur3e_follower")
@dataclass
class UR3eFollowerConfig(RobotConfig, UR3eArmConfig):
    def __post_init__(self):
        RobotConfig.__post_init__(self)
        UR3eArmConfig.__post_init__(self)