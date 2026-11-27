"""Two UR3e + Robotiq 2F-85 arms as one LeRobot robot.

Keys are the single-arm keys prefixed with left_/right_ (e.g. left_base.pos, right_gripper.pos), so a
bimanual dataset has 14 action dims. Each arm keeps its own servo thread and gripper thread; this class
only routes data and makes the two arms start, fault and stop together.
"""

import logging
from dataclasses import fields
from functools import cached_property

from lerobot.lerobot_types import RobotAction, RobotObservation
from lerobot.robots.robot import Robot
from lerobot.utils.bimanual import BimanualMixin
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from .config_bi_ur3e_follower import BiUR3eFollowerConfig
from .config_ur3e_follower import UR3eArmConfig, UR3eFollowerConfig
from .ur3e_follower import UR3eFollower

logger = logging.getLogger(__name__)


def _arm_config(
    arm: UR3eArmConfig, id_: str | None, calibration_dir, extra_cameras: dict
) -> UR3eFollowerConfig:
    kwargs = {f.name: getattr(arm, f.name) for f in fields(UR3eArmConfig)}
    kwargs["cameras"] = {**arm.cameras, **extra_cameras}
    return UR3eFollowerConfig(id=id_, calibration_dir=calibration_dir, **kwargs)


class BiUR3eFollower(BimanualMixin, Robot):
    config_class = BiUR3eFollowerConfig
    name = "bi_ur3e_follower"
    supports_position_hold = True  # both arms hold their last target in their servo threads

    def __init__(self, config: BiUR3eFollowerConfig):
        super().__init__(config)
        self.config = config
        # Top-level cameras are opened by the left arm, but keep unprefixed keys (same as lerobot's bi_so).
        self._top_level_cam_keys = set(config.cameras)
        self.left_arm = UR3eFollower(
            _arm_config(
                config.left_arm_config,
                f"{config.id}_left" if config.id else None,
                config.calibration_dir,
                config.cameras,
            )
        )
        self.right_arm = UR3eFollower(
            _arm_config(
                config.right_arm_config,
                f"{config.id}_right" if config.id else None,
                config.calibration_dir,
                {},
            )
        )
        self.cameras = {**self.left_arm.cameras, **self.right_arm.cameras}

    # ------------------------------------------------------------------ features
    def _prefix_cam(self, side: str, key: str) -> str:
        return key if side == "left" and key in self._top_level_cam_keys else f"{side}_{key}"

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        out: dict[str, type | tuple] = {}
        for side, arm in (("left", self.left_arm), ("right", self.right_arm)):
            for k, v in arm.observation_features.items():
                out[self._prefix_cam(side, k) if k in arm.cameras else f"{side}_{k}"] = v
        return out

    @cached_property
    def action_features(self) -> dict[str, type]:
        return {
            **{f"left_{k}": v for k, v in self.left_arm.action_features.items()},
            **{f"right_{k}": v for k, v in self.right_arm.action_features.items()},
        }

    # ------------------------------------------------------------------ lifecycle
    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        self.left_arm.connect(calibrate)
        try:
            self.right_arm.connect(calibrate)
        except BaseException:
            # Don't leave the left arm servoing on its own if the right one can't come up.
            self.left_arm.disconnect()
            raise
        logger.info(f"{self} connected.")

    @check_if_not_connected
    def disconnect(self) -> None:
        # Stop both even if the first one raises.
        try:
            if self.left_arm.is_connected:
                self.left_arm.disconnect()
        finally:
            if self.right_arm.is_connected:
                self.right_arm.disconnect()
        logger.info(f"{self} disconnected.")

    # ------------------------------------------------------------------ I/O
    @check_if_not_connected
    def get_observation(self) -> RobotObservation:
        obs: RobotObservation = {}
        for side, arm in (("left", self.left_arm), ("right", self.right_arm)):
            for k, v in arm.get_observation().items():
                obs[self._prefix_cam(side, k) if k in arm.cameras else f"{side}_{k}"] = v
        return obs

    @check_if_not_connected
    def send_action(self, action: RobotAction) -> RobotAction:
        # Check both arms before commanding either: if one arm has faulted (protective stop, gripper
        # error), the other must not receive a new target in the same tick.
        self.left_arm._raise_if_faulted()
        self.right_arm._raise_if_faulted()
        left = {k.removeprefix("left_"): v for k, v in action.items() if k.startswith("left_")}
        right = {k.removeprefix("right_"): v for k, v in action.items() if k.startswith("right_")}
        sent_left = self.left_arm.send_action(left)
        sent_right = self.right_arm.send_action(right)
        return {
            **{f"left_{k}": v for k, v in sent_left.items()},
            **{f"right_{k}": v for k, v in sent_right.items()},
        }