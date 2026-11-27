from dataclasses import dataclass, field

from lerobot.cameras import CameraConfig
from lerobot.robots.config import RobotConfig

from .config_ur3e_follower import UR3eArmConfig


@RobotConfig.register_subclass("bi_ur3e_follower")
@dataclass
class BiUR3eFollowerConfig(RobotConfig):
    """Two UR3e + Robotiq 2F-85 arms. Every per-arm setting of ur3e_follower is available under
    `--robot.left_arm_config.*` / `--robot.right_arm_config.*` (or in a YAML file via --config_path)."""

    left_arm_config: UR3eArmConfig
    right_arm_config: UR3eArmConfig

    # Cameras not attached to one arm (e.g. a scene camera). Their keys stay unprefixed in observations;
    # cameras declared under {left,right}_arm_config.cameras get a left_/right_ prefix.
    cameras: dict[str, CameraConfig] = field(default_factory=dict)

    def __post_init__(self):
        super().__post_init__()  # validates top-level camera width/height/fps
        if self.left_arm_config.robot_ip == self.right_arm_config.robot_ip:
            raise ValueError(
                f"left and right arms both use robot_ip={self.left_arm_config.robot_ip}: two control "
                "connections to one controller would fight. Set --robot.{left,right}_arm_config.robot_ip."
            )
        clash = set(self.cameras) & (set(self.left_arm_config.cameras) | set(self.right_arm_config.cameras))
        if clash:
            raise ValueError(f"Camera names {sorted(clash)} are used both top-level and on an arm.")