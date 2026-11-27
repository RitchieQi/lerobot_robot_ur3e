torun

lerobot-teleoperate --fps=30 \
  --robot.type=ur3e_follower --robot.robot_ip=192.168.56.102 --robot.id=ur3e \
  --robot.max_joint_speed_dps=30 --robot.catchup_speed_dps=10 \
  --teleop.type=omx_leader_ur --teleop.port=/dev/omx_leader --teleop.id=omx_leader_arm


UR reference

python scripts/ur_reference_pose.py --ip 192.168.56.102


Leader cali
lerobot-calibrate --teleop.type=omx_leader_ur --teleop.port=/dev/omx_leader --teleop.id=omx_leader_arm

### Set up PC
If you havent done so.

1. Install git and conda (miniforge)

```bash
sudo apt update && sudo apt install -y git wget
cd ~
wget "https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-$(uname)-$(uname -m).sh"
bash Miniforge3-$(uname)-$(uname -m).sh
```

2. Create a env
```bash
conda create -y -n lerobot python=3.12
conda activate lerobot
```


3. clone the repo
```bash
cd ~
git clone --recurse-submodules https://github.com/RitchieQi/lerobot_robot_ur3e.git
cd lerobot_robot_ur3e
```


4. Install LeRobot
```bash
python -m pip install -e "lerobot[dynamixel]"
python -m pip install -e .
```


### Set up the USB port

1. get access to serial ports, you may need to relog in to have it applied.
```bash
sudo usermod -aG dialout $USER
```

2. find the leader's serial number.
```bash
ls -l /dev/serial/by-id/
```
You should see something like ```usb-ROBOTIS_OpenRB-150_5B1FE97D50323952582E3120FF071D22-if00 -> ../../ttyACM0```. The serial number is the part between ```OpenRB-150_``` and ```-if00```. Note it and the ttyACM number.

3. Find the vender ID
```bash
udevadm info -a -n /dev/ttyACM0 | grep -m1 'ATTRS{idVendor}'
```

4. create the rule
```bash
sudo nano /etc/udev/rules.d/99-omx.rules
```
Paste the line with the vendor ID and serial number:
```
SUBSYSTEM=="tty", ATTRS{idVendor}=="<VENDOR>", ATTRS{serial}=="<SERIAL>", SYMLINK+="omx_leader_right", GROUP="dialout", MODE="0660"
```

5. load the rule
```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/omx_leader_right
```
Except ```/dev/omx_leader_right -> ttyACM0```.

### Cali the leader
1. run
```bash
cd ~/lerobot_robot_ur3e
lerobot-calibrate --teleop.type=omx_leader_ur --teleop.port=/dev/omx_leader_right --teleop.id=omx_bi_right
```
Follow the prompt

### Run a session
1. if omx side
```bash
conda activate lerobot
cd ~/lerobot_robot_ur3e
ur3e-leader-publisher --teleop.type=omx_leader_ur --teleop.port=/dev/omx_leader_right \
  --teleop.id=omx_bi_right --connect_endpoints='[udp/<ROBOT_PC_IP>:7447]'
```
  if UR side:
```bash
cd ~/lerobot_robot_ur3e
lerobot-teleoperate --fps=30 \
  --robot.type=ur3e_follower --robot.robot_ip=<UR_IP> --robot.id=ur3e_right \
  --robot.max_joint_speed_dps=30 --robot.catchup_speed_dps=10 \
  --teleop.type=remote_teleop
```

