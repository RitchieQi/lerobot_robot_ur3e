import math

import numpy as np

UR_JOINTS = ("base", "shoulder", "elbow", "wrist_1", "wrist_2", "wrist_3")
GRIPPER_KEY = "gripper.pos"  # 0 = fully open, 100 = fully closed
UR_ACTION_KEYS = tuple(f"{j}.pos" for j in UR_JOINTS) + (GRIPPER_KEY,)


UR_FROM_OMX = {
    "base": "shoulder_pan",
    "shoulder": "shoulder_lift",
    "elbow": "elbow_flex",
    "wrist_1": "wrist_flex",
    "wrist_2": None,
    "wrist_3": "wrist_roll",
}


def merge_joint_dict(defaults: dict, overrides: dict, what: str) -> dict:
    unknown = set(overrides) - set(UR_JOINTS)
    if unknown:
        raise ValueError(f"Unknown joint(s) {sorted(unknown)} in {what}; valid: {list(UR_JOINTS)}")
    return {**defaults, **overrides}


def omx_norm_to_rad(value: float) -> float:
    return value * math.pi / 100.0


def map_omx_to_ur(
    omx_rad: dict[str, float],
    omx_ref_rad: dict[str, float],
    ur_ref_rad: dict[str, float],
    signs: dict[str, float],
    scales: dict[str, float],
) -> dict[str, float]:
    q = {}
    for j in UR_JOINTS:
        src = UR_FROM_OMX[j]
        if src is None:
            q[j] = ur_ref_rad[j]
        else:
            q[j] = ur_ref_rad[j] + signs[j] * scales[j] * (omx_rad[src] - omx_ref_rad[src])
    return q


def gripper_fraction(value: float, open_value: float, closed_value: float) -> float:
    span = closed_value - open_value
    if abs(span) < 1e-6:
        return 0.0
    return float(np.clip((value - open_value) / span, 0.0, 1.0) * 100.0)


class JointRateLimiter:
    def __init__(self, q0: np.ndarray, dt: float, max_vel: float, max_acc: float):
        self.q = np.asarray(q0, dtype=float).copy()
        self.v = np.zeros_like(self.q)
        self.dt = dt
        self.max_vel = max_vel
        self.max_acc = max_acc

    def step(self, target: np.ndarray, max_vel: float | None = None) -> np.ndarray:
        vmax = self.max_vel if max_vel is None else max_vel
        err = np.asarray(target, dtype=float) - self.q
        dist = float(np.max(np.abs(err)))
        if dist < 1e-9:
            v_des = np.zeros_like(err)
        else:
            # Largest speed from which we can still stop within `dist` when decelerating by
            # max_acc*dt per tick (exact discrete-time braking bound, so no overshoot).
            adt = self.max_acc * self.dt
            v_brake = adt * (math.sqrt(0.25 + 2.0 * dist / (adt * self.dt)) - 0.5)
            speed = min(vmax, v_brake, dist / self.dt)
            v_des = err / dist * speed
        dv = v_des - self.v
        dv_max = self.max_acc * self.dt
        dv_norm = float(np.max(np.abs(dv)))
        if dv_norm > dv_max:
            dv *= dv_max / dv_norm
        self.v += dv
        self.q += self.v * self.dt
        # Terminal settle: once (almost) stopped on the target, land exactly on it.
        if (
            float(np.max(np.abs(np.asarray(target) - self.q))) < 1e-6
            and float(np.max(np.abs(self.v))) < dv_max
        ):
            self.q = np.asarray(target, dtype=float).copy()
            self.v[:] = 0.0
        return self.q.copy()