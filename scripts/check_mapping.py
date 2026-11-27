import argparse
import math
import time

import yaml

from lerobot_robot_ur3e import OmxLeaderUR, OmxLeaderURConfig
from lerobot_robot_ur3e.joints import UR_JOINTS

def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--ur-ip", required=True)
    p.add_argument("--port", default="/dev/omx_leader")
    p.add_argument("--id", default="omx_leader_arm")
    p.add_argument("--signs", default=None, help="e.g. '{shoulder: -1, elbow: -1}'")
    p.add_argument("--ref", default=None, help="UR reference pose (deg), e.g. '{base: 0, shoulder: -90}'")
    p.add_argument("--hz", type=float, default=10.0)
    args = p.parse_args()

    import rtde_receive

    cfg_kwargs = {"port": args.port, "id": args.id}
    if args.signs:
        cfg_kwargs["joint_signs"] = {k: float(v) for k, v in yaml.safe_load(args.signs).items()}
    if args.ref:
        cfg_kwargs["ur_reference_deg"] = {k: float(v) for k, v in yaml.safe_load(args.ref).items()}
    teleop = OmxLeaderUR(OmxLeaderURConfig(**cfg_kwargs))
    rr = rtde_receive.RTDEReceiveInterface(args.ur_ip)
    teleop.connect(calibrate=False)
    if teleop.ur_map is None:
        raise SystemExit("No OMX->UR mapping found: run lerobot-calibrate first.")
    
    print("signs:", teleop.config.joint_signs)
    print("reference (deg):", teleop.config.ur_reference_deg)
    header = f"{'joint':<9}{'target':>9}{'actual':>9}{'diff':>8}"
    lines = len(UR_JOINTS) + 2
    try:
        first = True
        while True:
            t0 = time.monotonic()
            act = teleop.get_action()
            q = rr.getActualQ()
            if not first:
                print(f"\033[{lines}A", end="")
            first = False
            print(header)
            for j, actual in zip(UR_JOINTS, q, strict=True):
                tgt = math.degrees(act[f"{j}.pos"])
                cur = math.degrees(actual)
                print(f"{j:<9}{tgt:>9.1f}{cur:>9.1f}{tgt - cur:>8.1f}")
            print(f"{'gripper':<9}{act['gripper.pos']:>9.0f}{'':>9}{'':>8}")
            time.sleep(max(0.0, 1.0 / args.hz - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        teleop.disconnect()
        rr.disconnect()

if __name__ == "__main__":
    main()
