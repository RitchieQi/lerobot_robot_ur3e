"""Hardware-free tests: fake ur_rtde + fake Robotiq socket + fake OMX bus.
Run: pytest -q tests/
"""

import json
import math
import sys
import threading
import time
import types

import numpy as np
import pytest

from lerobot_robot_ur3e import joints
from lerobot_robot_ur3e.joints import UR_JOINTS, JointRateLimiter, map_omx_to_ur


# ----------------------------------------------------------------------------- pure maths
def test_rate_limiter_converges_without_overshoot():
    dt, vmax, amax = 1 / 500, math.radians(90), math.radians(400)
    lim = JointRateLimiter(np.zeros(6), dt, vmax, amax)
    target = np.radians([60, -30, 10, 0, 0, 5])
    prev = lim.q.copy()
    peak_speed = 0.0
    for _ in range(3000):
        q = lim.step(target)
        peak_speed = max(peak_speed, np.max(np.abs(q - prev)) / dt)
        assert np.all(q[target > 0] <= target[target > 0] + 1e-5)  # overshoot < 0.001 deg
        prev = q
    assert np.allclose(lim.q, target, atol=1e-4)
    assert peak_speed <= vmax + 1e-6
    # synchronised: joints moved proportionally (straight line in joint space)
    lim2 = JointRateLimiter(np.zeros(6), dt, vmax, amax)
    for _ in range(100):
        q = lim2.step(target)
    ratio = q[1] / q[0]
    assert ratio == pytest.approx(target[1] / target[0], rel=1e-6)


def test_mapping_is_identity_at_reference():
    omx_ref = {m: 0.3 for m in joints.UR_FROM_OMX.values() if m}
    ur_ref = dict(zip(UR_JOINTS, np.radians([0, -90, 90, -90, -90, 0]), strict=True))
    ones = dict.fromkeys(UR_JOINTS, 1.0)
    assert map_omx_to_ur(omx_ref, omx_ref, ur_ref, ones, ones) == pytest.approx(ur_ref)
    moved = dict(omx_ref, elbow_flex=0.3 + 0.2)
    signs = dict(ones, elbow=-1.0)
    q = map_omx_to_ur(moved, omx_ref, ur_ref, signs, ones)
    assert q["elbow"] == pytest.approx(ur_ref["elbow"] - 0.2)
    assert q["wrist_2"] == ur_ref["wrist_2"]


def test_gripper_fraction_either_direction():
    assert joints.gripper_fraction(60, 60, 10) == 0
    assert joints.gripper_fraction(10, 60, 10) == 100
    assert joints.gripper_fraction(35, 60, 10) == pytest.approx(50)
    assert joints.gripper_fraction(80, 20, 80) == 100


def test_omx_norm_to_rad():
    assert joints.omx_norm_to_rad(100) == pytest.approx(math.pi)


# ----------------------------------------------------------------------------- fake hardware
class FakeUR:
    def __init__(self):
        self.q = list(np.radians([0, -90, 90, -90, -90, 0]))
        self.servo_calls = []
        self.protective = False
        self.lock = threading.Lock()


FAKE = FakeUR()


class FakeRecv:
    def __init__(self, ip):
        pass

    def getSafetyMode(self):
        return 1

    def getRobotMode(self):
        return 7

    def getActualQ(self):
        return list(FAKE.q)

    def isProtectiveStopped(self):
        return FAKE.protective

    def isEmergencyStopped(self):
        return False

    def disconnect(self):
        pass


class FakeCtrl:
    def __init__(self, ip):
        self.running = True

    def initPeriod(self):
        return time.perf_counter()

    def waitPeriod(self, t0):
        time.sleep(max(0, 0.002 - (time.perf_counter() - t0)))

    def isProgramRunning(self):
        return self.running

    def servoJ(self, q, v, a, t, look, gain):
        FAKE.q = list(q)  # perfect tracking
        FAKE.servo_calls.append(q)
        return True

    def servoStop(self):
        pass

    def stopScript(self):
        self.running = False

    def disconnect(self):
        pass


@pytest.fixture
def fake_rtde(monkeypatch):
    rc = types.ModuleType("rtde_control")
    rc.RTDEControlInterface = FakeCtrl
    rr = types.ModuleType("rtde_receive")
    rr.RTDEReceiveInterface = FakeRecv
    monkeypatch.setitem(sys.modules, "rtde_control", rc)
    monkeypatch.setitem(sys.modules, "rtde_receive", rr)
    FAKE.__init__()
    yield FAKE


class FakeGripperServer:
    """Speaks the Robotiq URCap protocol on a local TCP port."""

    def __init__(self):
        import socket

        self.vars = {"ACT": 0, "STA": 0, "POS": 0, "GTO": 0, "SPE": 0, "FOR": 0, "ATR": 0}
        self.log = []
        self.srv = socket.socket()
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(1)
        self.port = self.srv.getsockname()[1]
        threading.Thread(target=self._serve, daemon=True).start()

    def _serve(self):
        conn, _ = self.srv.accept()
        buf = b""
        while True:
            data = conn.recv(1024)
            if not data:
                return
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                parts = line.decode().split()
                self.log.append(" ".join(parts))
                if parts[0] == "SET":
                    for k, v in zip(parts[1::2], parts[2::2], strict=True):
                        self.vars[k] = int(v)
                    self.vars["STA"] = 3 if self.vars["ACT"] == 1 else 0
                    if self.vars["GTO"] == 1:
                        self.vars["POS"] = self.vars.get("POS", 0)
                    conn.sendall(b"ack")
                else:
                    conn.sendall(f"{parts[1]} {self.vars[parts[1]]}\n".encode())


def test_robot_end_to_end(fake_rtde, monkeypatch):
    from lerobot_robot_ur3e import UR3eFollower, UR3eFollowerConfig

    srv = FakeGripperServer()
    cfg = UR3eFollowerConfig(id="t", robot_ip="127.0.0.1", gripper_port=srv.port, servo_rate_hz=500)
    robot = UR3eFollower(cfg)
    robot.connect()
    try:
        _drive(robot, srv, fake_rtde)
    finally:
        if robot.is_connected:
            robot.disconnect()


def _drive(robot, srv, fake_rtde):
    assert "SET ACT 1" in srv.log  # activated

    obs = robot.get_observation()
    assert set(obs) == set(robot.observation_features)

    # leader asks for a pose 30 deg away on base, plus an out-of-limits shoulder (+20 deg > 0 limit)
    start = np.array(fake_rtde.q)
    target = start.copy()
    target[0] += math.radians(30)
    act = {f"{j}.pos": float(v) for j, v in zip(UR_JOINTS, target, strict=True)}
    act["shoulder.pos"] = math.radians(20)
    act["gripper.pos"] = 100.0
    sent = robot.send_action(act)
    assert sent["shoulder.pos"] == pytest.approx(0.0)  # clamped to soft limit

    t0 = time.time()
    time.sleep(0.5)
    q = np.array(fake_rtde.q)
    # catch-up speed is 20 deg/s -> after 0.5 s moved at most ~10 deg on base
    assert math.degrees(q[0] - start[0]) <= 0.5 * 20 + 1.0
    # wait for convergence
    expected = target.copy()
    expected[1] = 0.0  # shoulder clamped
    while time.time() - t0 < 10 and np.max(np.abs(np.array(fake_rtde.q) - expected)) > 1e-4:
        time.sleep(0.05)
    assert fake_rtde.q[0] == pytest.approx(target[0], abs=1e-3)
    assert fake_rtde.q[1] == pytest.approx(0.0, abs=1e-3)
    assert srv.vars["POS"] == 255 and srv.vars["GTO"] == 1

    # protective stop is surfaced on the next send_action
    fake_rtde.protective = True
    time.sleep(0.05)
    with pytest.raises(RuntimeError, match="protective"):
        robot.send_action(act)


def test_robot_dry_run_never_servos(fake_rtde):
    from lerobot_robot_ur3e import UR3eFollower, UR3eFollowerConfig

    robot = UR3eFollower(UR3eFollowerConfig(id="t", robot_ip="x", dry_run=True, use_gripper=False))
    robot.connect()
    act = {f"{j}.pos": 0.1 for j in UR_JOINTS} | {"gripper.pos": 50.0}
    robot.send_action(act)
    time.sleep(0.1)
    assert fake_rtde.servo_calls == []
    robot.disconnect()


def test_robot_rejects_raw_omx_actions(fake_rtde):
    from lerobot_robot_ur3e import UR3eFollower, UR3eFollowerConfig

    robot = UR3eFollower(UR3eFollowerConfig(id="t", robot_ip="x", dry_run=True, use_gripper=False))
    robot.connect()
    with pytest.raises(KeyError, match="omx_leader_ur"):
        robot.send_action({"shoulder_pan.pos": 0.0})
    robot.disconnect()


# ----------------------------------------------------------------------------- teleop
def test_teleop_mapping_with_fake_leader(tmp_path, monkeypatch):
    from lerobot_robot_ur3e import OmxLeaderUR, OmxLeaderURConfig

    readings = {
        "shoulder_pan.pos": 0.0,
        "shoulder_lift.pos": -10.0,
        "elbow_flex.pos": 20.0,
        "wrist_flex.pos": 5.0,
        "wrist_roll.pos": 0.0,
        "gripper.pos": 60.0,
    }
    cfg = OmxLeaderURConfig(port="/dev/null", id="lead", calibration_dir=tmp_path)
    tel = OmxLeaderUR(cfg)
    monkeypatch.setattr(type(tel.leader), "is_connected", property(lambda s: True))
    monkeypatch.setattr(type(tel.leader), "is_calibrated", property(lambda s: True))
    monkeypatch.setattr(tel.leader, "get_action", lambda: dict(readings))

    # step 1 reads at gripper 60, step 2 at gripper 10
    calls = {"n": 0}

    def scripted_input(_):
        calls["n"] += 1
        if calls["n"] == 2:
            readings["gripper.pos"] = 10.0
        return ""

    monkeypatch.setattr("builtins.input", scripted_input)
    tel.calibrate()
    saved = json.loads((tmp_path / "lead_ur_map.json").read_text())
    assert saved["gripper_open"] == 60.0 and saved["gripper_closed"] == 10.0

    readings["gripper.pos"] = 60.0
    act = tel.get_action()
    assert act["shoulder.pos"] == pytest.approx(math.radians(-90))
    assert act["gripper.pos"] == 0.0
    readings["elbow_flex.pos"] = 20.0 + 50.0  # +50 units = +90 deg
    act = tel.get_action()
    assert math.degrees(act["elbow.pos"]) == pytest.approx(90 + 90)

    # mapping persisted -> new instance is calibrated without prompting
    tel2 = OmxLeaderUR(cfg)
    assert tel2.ur_map == saved


def test_partial_dict_overrides_merge_onto_defaults():
    from lerobot_robot_ur3e import OmxLeaderURConfig, UR3eFollowerConfig

    t = OmxLeaderURConfig(port="p", joint_signs={"elbow": -1.0})
    assert t.joint_signs["elbow"] == -1.0 and t.joint_signs["base"] == 1.0
    r = UR3eFollowerConfig(joint_limits_deg={"elbow": [-120.0, 120.0]})
    assert r.joint_limits_deg["elbow"] == [-120.0, 120.0] and r.joint_limits_deg["base"] == [-180.0, 180.0]
    with pytest.raises(ValueError, match="Unknown joint"):
        OmxLeaderURConfig(port="p", joint_signs={"elbo": -1.0})


def test_tracks_a_moving_leader_smoothly():
    """30 deg amplitude, 0.5 Hz sine on every joint (~94 deg/s peak, faster than the 90 deg/s cap):
    accelerations stay bounded and the command follows."""
    dt, vmax, amax = 1 / 500, math.radians(90), math.radians(400)
    lim = JointRateLimiter(np.zeros(6), dt, vmax, amax)
    v_prev, worst_acc, lag = np.zeros(6), 0.0, []
    for k in range(5000):
        tgt = np.full(6, math.radians(30) * math.sin(2 * math.pi * 0.5 * k * dt))
        q_old = lim.q.copy()
        q = lim.step(tgt)
        v = (q - q_old) / dt
        worst_acc = max(worst_acc, float(np.max(np.abs(v - v_prev))) / dt)
        v_prev = v
        if k > 1000:
            lag.append(float(np.max(np.abs(tgt - q))))
    assert worst_acc <= amax * 1.01
    assert math.degrees(max(lag)) < 15
