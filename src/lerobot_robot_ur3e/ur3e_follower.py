import logging
import math
import threading
from functools import cached_property

import numpy as np
from lerobot.cameras import make_cameras_from_configs
from lerobot.lerobot_types import RobotAction, RobotObservation
from lerobot.robots.robot import Robot
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from .config_ur3e_follower import UR3eFollowerConfig
from .joints import GRIPPER_KEY, UR_JOINTS, JointRateLimiter
from .robotiq_gripper import GripperWorker, RobotiqGripper

logger = logging.getLogger(__name__)

SAFETY_MODE_NORMAL = 1
ROBOT_MODE_RUNNING = 7


def _import_rtde():
    # Imported lazily so the plugin (and its config) can be loaded on machines without ur_rtde.
    import rtde_control
    import rtde_receive

    return rtde_control, rtde_receive


class UR3eFollower(Robot):
    config_class = UR3eFollowerConfig
    name = "ur3e_follower"
    # The servo thread keeps servoing the last target, so the last command is held between actions.
    supports_position_hold = True

    def __init__(self, config: UR3eFollowerConfig):
        super().__init__(config)
        self.config = config
        self.cameras = make_cameras_from_configs(config.cameras)

        self._lo = np.deg2rad([config.joint_limits_deg[j][0] for j in UR_JOINTS])
        self._hi = np.deg2rad([config.joint_limits_deg[j][1] for j in UR_JOINTS])

        self._rtde_c = None
        self._rtde_r = None
        self._gripper: GripperWorker | None = None
        self._connected = False

        self._target: np.ndarray | None = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._servo_thread: threading.Thread | None = None
        self._servo_error: BaseException | None = None

    # ------------------------------------------------------------------ features
    @property
    def _joint_ft(self) -> dict[str, type]:
        return {f"{j}.pos": float for j in UR_JOINTS} | {GRIPPER_KEY: float}

    @property
    def _cameras_ft(self) -> dict[str, tuple]:
        return {cam: (cfg.height, cfg.width, 3) for cam, cfg in self.config.cameras.items()}

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        return {**self._joint_ft, **self._cameras_ft}

    @cached_property
    def action_features(self) -> dict[str, type]:
        return self._joint_ft

    # ------------------------------------------------------------------ lifecycle
    @property
    def is_connected(self) -> bool:
        return self._connected and all(cam.is_connected for cam in self.cameras.values())

    @property
    def is_calibrated(self) -> bool:
        return True  # UR joints are absolute; nothing to calibrate on the follower side.

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        cfg = self.config
        rtde_control, rtde_receive = _import_rtde()

        self._rtde_r = rtde_receive.RTDEReceiveInterface(cfg.robot_ip)
        safety, mode = self._rtde_r.getSafetyMode(), self._rtde_r.getRobotMode()
        if safety != SAFETY_MODE_NORMAL or mode != ROBOT_MODE_RUNNING:
            self._rtde_r.disconnect()
            raise RuntimeError(
                f"UR3e not ready (safety mode {safety}, robot mode {mode}). Release brakes / clear "
                "protective stop in PolyScope, then retry."
            )

        if not cfg.dry_run:
            # Uploads the ur_rtde control script; the robot must be in Remote Control mode.
            self._rtde_c = rtde_control.RTDEControlInterface(cfg.robot_ip)

        if cfg.use_gripper:
            g = RobotiqGripper(cfg.robot_ip, cfg.gripper_port)
            g.connect()
            if not cfg.dry_run and cfg.activate_gripper and not g.is_active():
                logger.warning("Activating Robotiq 2F-85: the fingers will open/close once.")
                g.activate()
            self._gripper = GripperWorker(
                g, cfg.gripper_speed, cfg.gripper_force, cfg.gripper_deadband, cfg.gripper_rate_hz
            )
            self._gripper.start()

        for cam in self.cameras.values():
            cam.connect()

        if not cfg.dry_run:
            self._stop.clear()
            self._servo_error = None
            self._target = None
            self._servo_thread = threading.Thread(target=self._servo_loop, name="ur3e-servo", daemon=True)
            self._servo_thread.start()

        self._connected = True
        logger.info(f"{self} connected{' (DRY RUN: arm and gripper will not move)' if cfg.dry_run else ''}.")

    @check_if_not_connected
    def disconnect(self) -> None:
        self._stop.set()
        if self._servo_thread is not None:
            self._servo_thread.join(timeout=2.0)
            self._servo_thread = None
        if self._rtde_c is not None:
            try:
                self._rtde_c.servoStop()
                self._rtde_c.stopScript()
            finally:
                self._rtde_c.disconnect()
                self._rtde_c = None
        if self._gripper is not None:
            self._gripper.stop()
            self._gripper.gripper.disconnect()
            self._gripper = None
        if self._rtde_r is not None:
            self._rtde_r.disconnect()
            self._rtde_r = None
        for cam in self.cameras.values():
            cam.disconnect()
        self._connected = False
        logger.info(f"{self} disconnected.")

    # ------------------------------------------------------------------ I/O
    @check_if_not_connected
    def get_observation(self) -> RobotObservation:
        q = self._rtde_r.getActualQ()
        obs: RobotObservation = {f"{j}.pos": float(v) for j, v in zip(UR_JOINTS, q, strict=True)}
        obs[GRIPPER_KEY] = self._gripper.measured / 255.0 * 100.0 if self._gripper else 0.0
        for cam_key, cam in self.cameras.items():
            obs[cam_key] = cam.read_latest()
        return obs

    @check_if_not_connected
    def send_action(self, action: RobotAction) -> RobotAction:
        self._raise_if_faulted()
        missing = [k for k in self.action_features if k not in action]
        if missing:
            raise KeyError(
                f"{self} expects {list(self.action_features)}, missing {missing}. "
                "Use --teleop.type=omx_leader_ur (it outputs UR joint space), not omx_leader."
            )

        q = np.array([action[f"{j}.pos"] for j in UR_JOINTS], dtype=float)
        if not np.all(np.isfinite(q)):
            raise ValueError(f"Non-finite joint target: {q}")
        q = np.clip(q, self._lo, self._hi)
        grip = float(np.clip(action[GRIPPER_KEY], 0.0, 100.0))

        if not self.config.dry_run:
            with self._lock:
                self._target = q
            if self._gripper is not None:
                self._gripper.set_target(round(grip * 2.55))

        sent = {f"{j}.pos": float(v) for j, v in zip(UR_JOINTS, q, strict=True)}
        sent[GRIPPER_KEY] = grip
        return sent

    # ------------------------------------------------------------------ internals
    def _raise_if_faulted(self) -> None:
        if self._servo_error is not None:
            raise RuntimeError(f"UR3e servo loop stopped: {self._servo_error}") from self._servo_error
        if self._gripper is not None and self._gripper.error is not None:
            raise RuntimeError(f"Robotiq gripper stopped: {self._gripper.error}") from self._gripper.error

    def _servo_loop(self) -> None:
        cfg = self.config
        dt = 1.0 / cfg.servo_rate_hz
        track_v = math.radians(cfg.max_joint_speed_dps)
        catch_v = math.radians(cfg.catchup_speed_dps)
        thr = math.radians(cfg.catchup_threshold_deg)
        limiter = JointRateLimiter(
            np.array(self._rtde_r.getActualQ()), dt, track_v, math.radians(cfg.max_joint_acc_dps2)
        )
        catching_up = True  # always start slowly: the first leader pose may be far from the arm
        try:
            while not self._stop.is_set():
                t_start = self._rtde_c.initPeriod()
                if self._rtde_r.isProtectiveStopped() or self._rtde_r.isEmergencyStopped():
                    raise RuntimeError("protective/emergency stop")
                if not self._rtde_c.isProgramRunning():
                    raise RuntimeError("ur_rtde control script is no longer running")

                with self._lock:
                    target = limiter.q if self._target is None else self._target
                err = float(np.max(np.abs(target - limiter.q)))
                if catching_up and err < thr / 2:
                    catching_up = False
                    logger.info("UR3e caught up with the leader: full-speed tracking.")
                elif not catching_up and err > 3 * thr:
                    catching_up = True
                    logger.warning(f"Target jumped {math.degrees(err):.0f} deg: slow catch-up.")

                q_cmd = limiter.step(target, catch_v if catching_up else track_v)
                if not self._rtde_c.servoJ(
                    q_cmd.tolist(), 0.0, 0.0, dt, cfg.servo_lookahead_time, cfg.servo_gain
                ):
                    raise RuntimeError("servoJ was rejected by the controller")
                self._rtde_c.waitPeriod(t_start)
        except BaseException as e:  # surfaced to the main thread on the next send_action
            logger.exception("UR3e servo loop stopped")
            self._servo_error = e
        finally:
            try:
                self._rtde_c.servoStop()
            except Exception:  # best effort: the loop is already stopping
                logger.debug("servoStop failed while stopping the servo loop", exc_info=True)