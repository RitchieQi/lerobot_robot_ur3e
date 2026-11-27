from dataclasses import dataclass, field

from lerobot.teleoperators.config import TeleoperatorConfig

from .joints import merge_joint_dict


def _default_ur_reference_deg() -> dict[str, float]:
    return {"base": -90, "shoulder": -45, "elbow": -145, "wrist_1": -50, "wrist_2": 90, "wrist_3": 0}

def _ones() -> dict[str, float]:
    return {"base": 1.0, "shoulder": 1.0, "elbow": 1.0, "wrist_1": 1.0, "wrist_2": 1.0, "wrist_3": 1.0}


def _default_signs() -> dict[str, float]:
    # Measured on our setup: the OMX pitch joints count opposite to the UR3e's.
    return {"base": 1.0, "shoulder": -1.0, "elbow": -1.0, "wrist_1": -1.0, "wrist_2": 1.0, "wrist_3": 1.0}


@dataclass
class OmxLeaderURArmConfig:
    port: str = "/dev/ttyACM0"
    gripper_open_pos: float = 60.0

    ur_reference_deg: dict[str, float] = field(default_factory=_default_ur_reference_deg)
    joint_signs: dict[str, float] = field(default_factory=_default_signs)
    joint_scales: dict[str, float] = field(default_factory=_ones)

    def __post_init__(self):
        self.ur_reference_deg = merge_joint_dict(
            _default_ur_reference_deg(), self.ur_reference_deg, "ur_reference_deg"
        )
        self.joint_signs = merge_joint_dict(_default_signs(), self.joint_signs, "joint_signs")
        self.joint_scales = merge_joint_dict(_ones(), self.joint_scales, "joint_scales")
    
@TeleoperatorConfig.register_subclass("omx_leader_ur")
@dataclass
class OmxLeaderURConfig(TeleoperatorConfig, OmxLeaderURArmConfig):
    def __post_init__(self):
        OmxLeaderURArmConfig.__post_init__(self)