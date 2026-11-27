from dataclasses import dataclass

from lerobot.teleoperators.config import TeleoperatorConfig

from .config_omx_leader_ur import OmxLeaderURArmConfig


@TeleoperatorConfig.register_subclass("bi_omx_leader_ur")
@dataclass
class BiOmxLeaderURConfig(TeleoperatorConfig):
    """Two OMX leaders, each mapped onto its own UR3e. Every per-arm setting of omx_leader_ur (port,
    ur_reference_deg, joint_signs, ...) is available under `--teleop.left_arm_config.*` /
    `--teleop.right_arm_config.*`. Calibration files are stored per arm as `<id>_left` / `<id>_right`."""

    left_arm_config: OmxLeaderURArmConfig
    right_arm_config: OmxLeaderURArmConfig

    def __post_init__(self):
        if self.left_arm_config.port == self.right_arm_config.port:
            raise ValueError(f"left and right leaders both use port {self.left_arm_config.port}.")