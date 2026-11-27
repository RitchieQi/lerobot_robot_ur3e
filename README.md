torun

lerobot-teleoperate --fps=30 \
  --robot.type=ur3e_follower --robot.robot_ip=192.168.56.102 --robot.id=ur3e \
  --robot.max_joint_speed_dps=30 --robot.catchup_speed_dps=10 \
  --teleop.type=omx_leader_ur --teleop.port=/dev/omx_leader --teleop.id=omx_leader_arm


UR reference

python scripts/ur_reference_pose.py --ip 192.168.56.102


Leader cali
lerobot-calibrate --teleop.type=omx_leader_ur --teleop.port=/dev/omx_leader --teleop.id=omx_leader_arm
