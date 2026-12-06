# ROS 2 Robotic Arm (Lab 3 — Autonomous Pick-and-Place)

4-DOF robotic arm + 2-finger gripper in **ROS 2 Humble**, **Gazebo Fortress**, and **RViz2**, with analytical FK/IK ([docs/LAB3_KINEMATICS.md](docs/LAB3_KINEMATICS.md)), a `/pick_and_place` action server, optional MoveIt 2 support, and an Arduino serial bridge.

## 1. Install dependencies & build

```bash
sudo apt update
sudo apt install -y ros-humble-ros-gz ros-humble-rviz2 \
  ros-humble-robot-state-publisher python3-colcon-common-extensions \
  python3-serial python3-tk build-essential

cd ~/Downloads/lab3_package
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

## 2. Run the simulation (Gazebo + RViz2)

**Terminal 1:**
```bash
cd ~/Downloads/lab3_package
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch arm_simulation simulation_humble.launch.py
```
> If Gazebo's 3D window looks blank, launch with:
> `LIBGL_ALWAYS_SOFTWARE=1 ros2 launch arm_simulation simulation_humble.launch.py`

*(No-Gazebo mode: run `ros2 run arm_control sim_state` instead of Gazebo.)*

## 3. Run autonomous pick-and-place

The red 30 mm cube starts on the ground at `(0.16, -0.08, 0.015)` m and the green drop marker is at `(0.20, 0.10, 0.001)` m.

**Terminal 2 — Start the action server:**
```bash
cd ~/Downloads/lab3_package
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run arm_control pick_and_place_server
```

**Terminal 3 — Send a pick-and-place goal:**
```bash
cd ~/Downloads/lab3_package
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 action send_goal /pick_and_place arm_interfaces/action/PickAndPlace \
  "{pick_pose: {position: {x: 0.16, y: -0.08, z: 0.008}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}, drop_pose: {position: {x: 0.2, y: 0.1, z: 0.04}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}" --feedback
```

## 4. Manual control (optional)

- **Slider GUI:**
  ```bash
  ros2 run arm_control sliders
  ```

- **Send a multi-point trajectory via CLI** (arm joints `joint1`..`joint4` only, within `[-1.5708, 1.5708]` rad and `<= 1.5 rad/s`):
  ```bash
  ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{
    joint_names: ['joint1', 'joint2', 'joint3', 'joint4'],
    points: [
      {positions: [-1.2217, -1.2217, 0.0, 0.0], time_from_start: {sec: 1, nanosec: 500000000}},
      {positions: [1.0472, -1.2217, 0.0, 0.0], time_from_start: {sec: 3, nanosec: 500000000}},
      {positions: [1.0472, 1.0472, 0.0, 0.0], time_from_start: {sec: 5, nanosec: 500000000}},
      {positions: [1.0472, -1.2217, 0.0, 0.0], time_from_start: {sec: 7, nanosec: 500000000}},
      {positions: [-1.2217, -1.2217, 0.0, 0.0], time_from_start: {sec: 9, nanosec: 500000000}}
    ]
  }"
  ```

- **Open / close the gripper via CLI** (`0.0` = open, `1.0` = closed):
  ```bash
  ros2 topic pub --once /arm_controller/gripper_command std_msgs/msg/Float64 "{data: 1.0}"
  ```

## 5. MoveIt 2 bonus (copy-paste)

One-time install:
```bash
sudo apt install -y ros-humble-moveit ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-ign-ros2-control
```

**Terminal 1 — Launch Gazebo + RViz2 + MoveIt 2:**
```bash
cd ~/Downloads/lab3_package
pkill -9 -f "ign gazebo"
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch arm_moveit_config moveit_gazebo.launch.py
```

**Terminal 2 — Run MoveIt 2 pick-and-place** *(after Terminal 1 prints `Configured and activated arm_controller`)*:
```bash
cd ~/Downloads/lab3_package
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run arm_moveit_config pick_and_place_moveit.py --sim-time
```

*(Mock hardware without Gazebo: run `ros2 launch arm_moveit_config moveit_mock.launch.py rviz:=true` in Terminal 1 and `ros2 run arm_moveit_config pick_and_place_moveit.py` in Terminal 2.)*

## 6. Hardware & tests

- **Arduino servos (dry-run / live):** `ros2 launch arm_simulation simulation_humble.launch.py hardware:=true dry_run:=false port:=/dev/ttyACM0` (firmware in [firmware/arm_servos/arm_servos.ino](firmware/arm_servos/arm_servos.ino)).
- **Unit tests:** `python3 -m unittest discover -s tests -v`
- **Kinematics & DH report:** [docs/LAB3_KINEMATICS.md](docs/LAB3_KINEMATICS.md) and [docs/Lab3_Kinematics_Report.pdf](docs/Lab3_Kinematics_Report.pdf).
