"""Two OMX leaders as one teleoperator, outputting left_/right_ prefixed UR3e joint targets."""

import logging
from dataclasses import fields

from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot.utils.bimanual import BimanualMixin
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from .config_bi_omx_leader_ur import BiOmxLeaderURConfig
from .config_omx_leader_ur import OmxLeaderURArmConfig, OmxLeaderURConfig
from .omx_leader_ur import OmxLeaderUR

logger = logging.getLogger(__name__)


def _arm_config(arm: OmxLeaderURArmConfig, id_: str | None, calibration_dir) -> OmxLeaderURConfig:
    kwargs = {f.name: getattr(arm, f.name) for f in fields(OmxLeaderURArmConfig)}
    return OmxLeaderURConfig(id=id_, calibration_dir=calibration_dir, **kwargs)


class BiOmxLeaderUR(BimanualMixin, Teleoperator):
    config_class = BiOmxLeaderURConfig
    name = "bi_omx_leader_ur"

    def __init__(self, config: BiOmxLeaderURConfig):
        super().__init__(config)
        self.config = config
        self.left_arm = OmxLeaderUR(
            _arm_config(
                config.left_arm_config, f"{config.id}_left" if config.id else None, config.calibration_dir
            )
        )
        self.right_arm = OmxLeaderUR(
            _arm_config(
                config.right_arm_config, f"{config.id}_right" if config.id else None, config.calibration_dir
            )
        )

    @property
    def action_features(self) -> dict[str, type]:
        return {
            **{f"left_{k}": v for k, v in self.left_arm.action_features.items()},
            **{f"right_{k}": v for k, v in self.right_arm.action_features.items()},
        }

    @property
    def feedback_features(self) -> dict[str, type]:
        return {}

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        self.left_arm.connect(calibrate)
        try:
            self.right_arm.connect(calibrate)
        except BaseException:
            self.left_arm.disconnect()
            raise
        logger.info(f"{self} connected.")

    @check_if_not_connected
    def disconnect(self) -> None:
        try:
            if self.left_arm.is_connected:
                self.left_arm.disconnect()
        finally:
            if self.right_arm.is_connected:
                self.right_arm.disconnect()
        logger.info(f"{self} disconnected.")

    @check_if_not_connected
    def get_action(self) -> dict[str, float]:
        left = self.left_arm.get_action()
        right = self.right_arm.get_action()
        return {
            **{f"left_{k}": v for k, v in left.items()},
            **{f"right_{k}": v for k, v in right.items()},
        }

    def send_feedback(self, feedback: dict[str, float]) -> None:
        raise NotImplementedError