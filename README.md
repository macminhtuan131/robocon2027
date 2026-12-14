Cách tạo mô phỏng này:  [Howtodothis.md](Howtodothis.md)
<img width="1818" height="970" alt="image" src="https://github.com/user-attachments/assets/1b4324a2-b4d9-446e-ab46-2c50d7c244ee" />

# Two-robot competition simulation — ROS 2 Lyrical / Gazebo Sim Jetty

The main Gazebo world models the 11 × 11 m ABU Robocon 2027 V1.1 field,
including the ground zones, ramps, stairs, Transfer Areas, six L1 Building
Spots, four L2 Building Spots, and both Mustika pillars. The world origin is
at the center of the ground floor, with red on negative X and blue on positive X.

Each team starts with 20 Earth Blocks in stacks of two. The 12 red/blue Sky
Blocks follow the layout and orientations in Rulebook Figure 4. The Mustika
starts on the ground pillar with the L2 receptacle empty.

The two existing skid-steer robots spawn on the outer Start/Retry Zones, one
per side, and use physical two-finger grippers. Separate SLAM Toolbox and Nav2
stacks are configured. The bundled demo maps and pick-and-place waypoints were
made for the earlier arena and need to be regenerated or recalibrated for this
field.

## Install (Ubuntu 26.04 / ROS 2 Lyrical / Gazebo Jetty)

```bash
sudo apt update
sudo apt install -y \
  ros-lyrical-ros-gz-sim ros-lyrical-ros-gz-bridge \
  ros-lyrical-gz-ros2-control ros-lyrical-ros2-controllers \
  ros-lyrical-xacro ros-lyrical-robot-state-publisher \
  ros-lyrical-slam-toolbox ros-lyrical-navigation2 \
  ros-lyrical-nav2-bringup ros-lyrical-rviz2 \
  ros-lyrical-tf2-tools python3-colcon-common-extensions
```

If an apt package name differs in the Lyrical repository snapshot, locate it
with `apt-cache search ros-lyrical-`.

## Build

```bash
source /opt/ros/lyrical/setup.bash
mkdir -p ~/robot_competition_ws/src
# Extract/copy this workspace so its src/ directory is ~/robot_competition_ws/src
cd ~/robot_competition_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Xây dựng và lưu bản đồ (SLAM)

Thực hiện lần lượt các bước dưới đây trong **4 terminal riêng biệt**. Giữ các terminal đang chạy cho đến khi hoàn tất quá trình tạo bản đồ.

**Terminal 1 – Khởi động mô phỏng**

```bash
ros2 launch robocon2027_competition_simulator competition.launch.py start_slam:=false start_navigation:=false
```

**Terminal 2 – Khởi động SLAM cho robot1**

```bash
ros2 launch robocon2027_competition_simulator mapping_robot1.launch.py
```

**Terminal 3 – Mở RViz2**

```bash
ros2 launch robocon2027_competition_simulator rviz_robot1.launch.py
```

**Terminal 4 – Điều khiển robot bằng bàn phím**

```bash
ros2 run robocon2027_competition_simulator 1keyboard_control
```

Sử dụng bàn phím để điều khiển robot di chuyển qua các khu vực của sân thi đấu. Theo dõi bản đồ được cập nhật trên RViz2 và bảo đảm robot đã quét đủ khu vực cần thiết.

### Lưu bản đồ

Sau khi hoàn tất quá trình xây dựng bản đồ, mở một terminal mới và chạy:

```bash
ros2 run nav2_map_server map_saver_cli \
  -t /robot1/map \
  -f robot1_map
```

Lệnh trên lưu bản đồ với tên `robot1_map` tại thư mục làm việc hiện tại (thường tạo ra hai tệp `robot1_map.yaml` và `robot1_map.pgm`).

## Chạy điều hướng bằng bản đồ đã lưu (Nav2)

Sau khi đã tạo và lưu bản đồ, thực hiện lần lượt các bước dưới đây. Mở **5 terminal riêng biệt** và giữ các tiến trình đang chạy.

**Terminal 1 – Khởi động mô phỏng, tắt SLAM và Navigation mặc định**

```bash
ros2 launch robocon2027_competition_simulator competition.launch.py start_slam:=false start_navigation:=false
```

**Terminal 2 – Khởi động Navigation cho robot1**

```bash
ros2 launch robocon2027_competition_simulator navigation_robot1.launch.py
```

**Terminal 3 – Mở RViz2**

```bash
ros2 launch robocon2027_competition_simulator rviz_robot1.launch.py
```

**Terminal 4 – Điều khiển robot bằng bàn phím (nếu cần)**

```bash
ros2 run robocon2027_competition_simulator 1keyboard_control
```

**Terminal 5 – Chạy chương trình gắp và đặt vật**

```bash
ros2 run robocon2027_competition_simulator robot1_pick_place
```

Trong RViz2, kiểm tra bản đồ và các khung tọa độ của robot. Sử dụng công cụ **2D Goal Pose** để gửi mục tiêu điều hướng nếu cần. Chương trình `robot1_pick_place` thực hiện quy trình gắp và đặt vật theo logic đã được cài đặt trong package.

> **Lưu ý:** Phần điều hướng sử dụng bản đồ đã lưu cần được cấu hình để `navigation_robot1.launch.py` nạp đúng tệp `robot1_map.yaml`. Đặt tệp bản đồ tại đúng vị trí mà launch file đang tham chiếu, hoặc cập nhật đường dẫn trong cấu hình Navigation. Nếu bản đồ không hiển thị trong RViz2, kiểm tra lại đường dẫn bản đồ, topic `/robot1/map` và các khung TF.

## Validate

```bash
ros2 node list
ros2 topic list | grep -E 'robot1|robot2|clock'
ros2 topic echo /robot1/scan
ros2 topic echo /robot2/scan
ros2 control list_controllers -c /robot1/controller_manager
ros2 control list_controllers -c /robot2/controller_manager
ros2 run tf2_ros tf2_echo robot1/odom robot1/base_link \
  --ros-args -r /tf:=/robot1/tf -r /tf_static:=/robot1/tf_static
ros2 run tf2_ros tf2_echo robot2/odom robot2/base_link \
  --ros-args -r /tf:=/robot2/tf -r /tf_static:=/robot2/tf_static
```

Drive test (TwistStamped):

```bash
ros2 topic pub --use-sim-time --rate 10 /robot1/diff_drive_controller/cmd_vel \
  geometry_msgs/msg/TwistStamped \
  "{header: {stamp: now}, twist: {linear: {x: 0.15}, angular: {z: 0.0}}}"
```

Lift and gripper commands:

```bash
ros2 topic pub --once /robot1/lift_position_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.20]}"
# Open gripper:
ros2 topic pub --once /robot1/gripper_position_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [-0.08, -0.08]}"
# Grasp 350 mm cube:
ros2 topic pub --once /robot1/gripper_position_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [-0.035, -0.035]}"
# Close gripper fully:
ros2 topic pub --once /robot1/gripper_position_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.08, 0.08]}"
```

The gripper coordinate is per finger in `[-0.0825, +0.0825]` m: `-0.08` m is
open, approximately `-0.035` m grasps the nominal 350 mm cube, and `+0.08` m is
fully closed. Verify axes and contact before grasp tests.

## Competition manager

```bash
ros2 service call /competition/start std_srvs/srv/Trigger "{}"
ros2 service call /competition/stop std_srvs/srv/Trigger "{}"
```

After independently verifying that a cube has been stably stacked, a strategy
may report its unique ID:

```bash
ros2 topic pub --once /competition/robot1/placed_block std_msgs/msg/String "{data: 'cube_red_01'}"
ros2 topic pub --once /competition/robot2/placed_block std_msgs/msg/String "{data: 'cube_blue_01'}"
ros2 topic echo /competition/scoreboard
```

The starter scoreboard trusts these event reports; it does not yet inspect
Gazebo object poses or contacts. For official judging, implement a referee
plugin/state estimator that verifies cube position, height, stability and ID.

## Gazebo Earth Block transfer practice

```bash
ros2 launch robocon2027_competition_simulator competition.launch.py transfer_demo:=true
```

This practice setup prepositions the red team's TR near Storage and BR on
Level 1. TR takes the top Earth Block from the front storage column, drives up
the ramp, releases it onto the Transfer Area, and backs away. BR uses its own
LiDAR, IMU, and odometry to find and lift the block. The robots run separate
controllers and do not exchange signals.

The practice referee observes Gazebo poses on its own. It awards 5 points once
the carried block settles completely inside the Transfer Area and TR withdraws.
The scoreboard retains those points after BR lifts it.

```bash
ros2 topic echo /competition/scoreboard
```

## Gazebo Builder Robot tower practice

```bash
ros2 launch robocon2027_competition_simulator competition.launch.py tower_demo:=true
```

This untimed practice setup starts BR on Level 1 with two Earth Blocks and a red-up
Sky Block already in the Transfer Area. BR uses its simulated onboard camera,
LiDAR, IMU, altimeter, and joint feedback to build on the shared L1 Building
Spot. It then crosses the 300 mm step with its retractable wheel axles and
uses its wrist to flip a blue-up Sky Block on a staged L2 tower. The tower
fixture uses existing game objects and keeps the official field geometry.
Use `tower_demo:=l1` to repeat stacking on its own, or `tower_demo:=l2` to
repeat the climb and cap flip from the foot of the step.

## Gazebo Mustika mission practice

```bash
ros2 launch robocon2027_competition_simulator competition.launch.py mustika_demo:=true
```

This untimed red-team practice starts with two complete towers, one on the
shared Level 1 Building Spot. TR checks the towers with its onboard camera,
retrieves the Mustika from the ground pillar, and holds it over the Transfer
Area. BR uses its own sensors to receive the Mustika directly, climb to Level 2,
and release it into the Central Pillar receptacle.

The practice referee uses Gazebo contacts and poses to verify the mandate,
handover, and enshrinement. It awards the 250 mission points once the Mustika is
stable in the receptacle. Read the practice result on `/competition/scoreboard`.

## Gazebo timed match trial

```bash
ros2 launch robocon2027_competition_simulator competition.launch.py timed_match:=true
```

Start the match after the four robots and their controllers are ready.

```bash
ros2 service call /competition/start std_srvs/srv/Trigger "{}"
ros2 topic echo /competition/scoreboard --full-length
```

Each team starts with a Transporter and Builder in its Start/Retry Zones and
attempts one Earth Block delivery and Level 1 foundation. An independent
referee tracks Gazebo object poses and gripper contacts. At 180 simulation
seconds it publishes the final score and pauses Gazebo. The supplied
strategies exercise the Earth Block route. The untimed practices above
exercise complete towers, Level 2 climbing, and Mustika enshrinement.

## Physical-grasp calibration

1. Verify finger joint axes, collision geometry and opening direction.
2. Tune cube/finger friction for the actual materials.
3. Increase finger effort gradually; avoid starting with high forces.
4. Test one cube at low lift speed and low robot acceleration.
5. Check slip while driving and turning.
6. Tune contact solver iterations and simulation step size if contact jitters.
7. Do not report a grasp/stack as successful just because a command was sent.

## Important limitations

- A 2D LiDAR only sees the cube at its scan height; it does not provide a
  reliable 3D grasp pose. Use a camera/vision node or known arena coordinates
  for final grasp alignment.
- Nav2 parameters are starting values. Calibrate the footprint, costmaps,
  velocity limits, scan source and TF on the real URDF.
- Dynamic opponent avoidance needs additional tuning; the obstacle layer is
  only a baseline.
- Skid-steer odometry is affected by wheel scrub. Measure effective wheel
  separation/radius on the actual simulated chassis.
- The launch and plugins must be validated on the exact Lyrical/Jetty package
  snapshot before treating the workspace as competition-ready.
