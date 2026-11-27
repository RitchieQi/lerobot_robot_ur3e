"""Read the UR3e's current joint pose, round it, and print it as the omx_leader_ur reference pose.

    python scripts/ur_reference_pose.py --ip <UR_IP>                 # read + print only (no motion)
    python scripts/ur_reference_pose.py --ip <UR_IP> --step 5        # round to 5 deg instead of 1
    python scripts/ur_reference_pose.py --ip <UR_IP> --move          # also moveJ onto the rounded pose

--move needs Remote Control mode, asks for confirmation, moves slowly, and refuses to move any joint by
more than --max-correction degrees (rounding should only ever be a small nudge).
"""

import argparse
import math

JOINTS = ("base", "shoulder", "elbow", "wrist_1", "wrist_2", "wrist_3")


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--ip", required=True)
    p.add_argument("--step", type=float, default=1.0, help="rounding step in degrees")
    p.add_argument("--move", action="store_true", help="moveJ the arm onto the rounded pose")
    p.add_argument("--speed-dps", type=float, default=10.0)
    p.add_argument("--max-correction", type=float, default=10.0, help="deg; refuse larger moves")
    args = p.parse_args()

    import rtde_receive

    rr = rtde_receive.RTDEReceiveInterface(args.ip)
    q_deg = [math.degrees(v) for v in rr.getActualQ()]
    q_round = [round(v / args.step) * args.step + 0.0 for v in q_deg]  # +0.0 turns -0.0 into 0.0
    rr.disconnect()

    print(f"{'joint':<9}{'actual':>10}{'rounded':>10}{'delta':>8}")
    for j, a, r in zip(JOINTS, q_deg, q_round, strict=True):
        print(f"{j:<9}{a:>10.2f}{r:>10.1f}{r - a:>8.2f}")

    w2 = q_round[4]
    if abs(abs(w2) - 90.0) > 15.0:
        print(
            f"\nWARNING: wrist_2 = {w2:g} deg. It is held fixed during teleop, and the OMX wrist only maps "
            "cleanly when it is near +/-90 deg (wrist_1 then pitches the tool in the arm plane like "
            "the OMX wrist_flex). Consider a pose with wrist_2 close to +/-90."
        )

    ref = ", ".join(f"{j}: {v:g}" for j, v in zip(JOINTS, q_round, strict=True))
    print("\nCLI (add to lerobot-calibrate / lerobot-teleoperate / lerobot-record):")
    print(f"  --teleop.ur_reference_deg='{{{ref}}}'")
    print("\nOr make it the default in config_omx_leader_ur.py -> _default_ur_reference_deg():")
    print("    return {" + ", ".join(f'"{j}": {v:g}' for j, v in zip(JOINTS, q_round, strict=True)) + "}")

    if not args.move:
        return
    worst = max(abs(r - a) for a, r in zip(q_deg, q_round, strict=True))
    if worst > args.max_correction:
        raise SystemExit(f"Refusing to move: a joint would move {worst:.1f} deg (> --max-correction).")
    if input(f"\nMove the arm onto the rounded pose (max {worst:.2f} deg, {args.speed_dps} deg/s)? [y/N] ") != "y":
        return

    import rtde_control

    rc = rtde_control.RTDEControlInterface(args.ip)
    try:
        ok = rc.moveJ([math.radians(v) for v in q_round], math.radians(args.speed_dps), math.radians(40.0))
        print("Done." if ok else "moveJ was rejected by the controller.")
    finally:
        rc.stopScript()
        rc.disconnect()


if __name__ == "__main__":
    main()