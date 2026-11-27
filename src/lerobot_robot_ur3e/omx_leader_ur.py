import json
import logging
import math

from lerobot.teleoperators.omx_leader import OmxLeader, OmxLeaderConfig
from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot.utils.decorators import check_if_not_connected

from .config_omx_leader_ur import OmxLeaderURConfig
from .joints import (
    GRIPPER_KEY,
    UR_FROM_OMX,
    UR_JOINTS,
    gripper_fraction,
    map_omx_to_ur,
    omx_norm_to_rad,
)

logger = logging.getLogger(__name__)

OMX_JOINTS = [src for src in UR_FROM_OMX.values() if src is not None]


class OmxLeaderUR(Teleoperator):
    config_class = OmxLeaderURConfig
    name = "omx_leader_ur"

    def __init__(self, config: OmxLeaderURConfig):
        super().__init__(config)
        self.config = config
        self.leader = OmxLeader(
            OmxLeaderConfig(
                port=config.port,
                id=config.id,
                calibration_dir=config.calibration_dir,
                gripper_open_pos=config.gripper_open_pos,
            )
        )
        self.map_fpath = self.calibration_dir / f"{self.id}_ur_map.json"
        self.ur_map: dict | None = None
        if self.map_fpath.is_file():
            self.ur_map = json.loads(self.map_fpath.read_text())

        self._ur_ref = {j: math.radians(config.ur_reference_deg[j]) for j in UR_JOINTS}

    @property
    def action_features(self) -> dict[str, type]:
        return {f"{j}.pos": float for j in UR_JOINTS} | {GRIPPER_KEY: float}

    @property
    def feedback_features(self) -> dict[str, type]:
        return {}

    @property
    def is_connected(self) -> bool:
        return self.leader.is_connected

    @property
    def is_calibrated(self) -> bool:
        return self.leader.is_calibrated and self.ur_map is not None

    def connect(self, calibrate: bool = True) -> None:
        self.leader.connect(calibrate=calibrate)
        if self.ur_map is None:
            if not calibrate:
                return  # lerobot-calibrate connects with calibrate=False, then calls calibrate()
            logger.info(f"No OMX->UR mapping at {self.map_fpath}; running mapping calibration.")
            self.calibrate()
        logger.info(f"{self} connected.")

    def calibrate(self) -> None:
        if not self.leader.is_calibrated:
            self.leader.calibrate()
        ref = ", ".join(f"{j}={v:g}" for j, v in self.config.ur_reference_deg.items())
        print(
            f"\n=== OMX -> UR3e mapping calibration: {self.id} ===\n"
            f"UR3e reference pose (deg): {ref}\n"
            "1) Put the OMX leader in the SAME pose as the UR3e reference (default: upper arm vertical,\n"
            "   forearm horizontal pointing forward, wrist pointing down, wrist roll neutral).\n"
            "   Let go of the gripper trigger."
        )
        input("   Hold it there and press ENTER...")
        raw = self.leader.get_action()
        omx_ref = {m: raw[f"{m}.pos"] for m in OMX_JOINTS}
        g_open = raw["gripper.pos"]
        input("2) Squeeze the leader gripper trigger fully, keep it squeezed, and press ENTER...")
        g_closed = self.leader.get_action()["gripper.pos"]
        if abs(g_closed - g_open) < 5:
            raise RuntimeError(f"Gripper barely moved ({g_open:.1f} -> {g_closed:.1f}); retry calibration.")

        self.ur_map = {"omx_ref": omx_ref, "gripper_open": g_open, "gripper_closed": g_closed}
        self.map_fpath.parent.mkdir(parents=True, exist_ok=True)
        self.map_fpath.write_text(json.dumps(self.ur_map, indent=4))
        print(f"Saved mapping to {self.map_fpath}")

    def configure(self) -> None:
        self.leader.configure()

    @check_if_not_connected
    def get_action(self) -> dict[str, float]:
        if self.ur_map is None:
            raise RuntimeError(f"{self} has no OMX->UR mapping; run lerobot-calibrate first.")
        raw = self.leader.get_action()
        omx_rad = {m: omx_norm_to_rad(raw[f"{m}.pos"]) for m in OMX_JOINTS}
        omx_ref_rad = {m: omx_norm_to_rad(v) for m, v in self.ur_map["omx_ref"].items()}
        q = map_omx_to_ur(
            omx_rad, omx_ref_rad, self._ur_ref, self.config.joint_signs, self.config.joint_scales
        )
        action = {f"{j}.pos": v for j, v in q.items()}
        action[GRIPPER_KEY] = gripper_fraction(
            raw["gripper.pos"], self.ur_map["gripper_open"], self.ur_map["gripper_closed"]
        )
        return action

    def send_feedback(self, feedback: dict[str, float]) -> None:
        raise NotImplementedError

    @check_if_not_connected
    def disconnect(self) -> None:
        self.leader.disconnect()
        logger.info(f"{self} disconnected.")