# Setup and usage

[Back to project overview](../README.md)

## Build and run

### 1. Prepare the workspace

These commands assume ROS 2 Jazzy is already installed on Ubuntu 24.04 and `rosdep` is initialised. Use a ROS-compatible system Python environment; an unrelated virtual environment may hide ROS packages.

For a **new checkout**:

```bash
mkdir -p ~/ros2_projects
cd ~/ros2_projects
git clone https://github.com/Shoaib3786/Perception-based-manipulator-5-DOF-.git roboArm_rosws
cd roboArm_rosws
source /opt/ros/jazzy/setup.bash

sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-moveit
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install
source install/setup.bash
```

If this workspace already exists, use it instead of cloning over it. Review and commit local changes before updating from GitHub. The build requires the Python `setup.py` and `setup.cfg` files included in this revision.

**In every new terminal**, run:

```bash
cd ~/ros2_projects/roboArm_rosws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```
or
```bash
source scripts/setup-venv.bash
```

### 2. Terminal 1 — simulation and controllers
custom image size argument provided so that different kind of detection model who ask different input image size could be integrated with the captured images easily. In this it uses  camera5(Claw link mounted camera) only.
```bash
ros2 launch roboarm_urdf_description gazebo.launch.py image_width:=640 image_height:=480
```

This starts Gazebo with `perception_world2.sdf`, spawns the arm, starts `robot_state_publisher`, bridges the camera and clock topics, and spawns the three controllers. There is no need to launch another controller manager.

To select the other supplied world:

```bash
ros2 launch roboarm_urdf_description gazebo.launch.py \
  world:="$(ros2 pkg prefix --share roboarm_urdf_description)/worlds/perception_world.sdf"
```

Use only one of these simulation commands at a time.

### 3. Terminal 2 — 2D segmentation

```bash
ros2 run perception_roboarm segmentation_node --ros-args -p use_sim_time:=true
```

The OpenCV windows show the original image, accepted mask and labelled regions. This node requires a graphical desktop. Press `q` in an image window or Ctrl+C to stop it.

### 4. Terminal 3 — depth fusion

```bash
ros2 run perception_roboarm depth_node --ros-args -p use_sim_time:=true
```

The node waits for calibration and exactly matching depth/segmentation timestamps. It publishes `/perception/red/points`, `/perception/pink/points` and `/perception/green/points`, including empty clouds when a colour disappears.


### 5. Terminal 4 — Grasping and Reaching to Target location combined (motion_pick.launch.py)
```bash
ros2 launch roboarm_motion pick.launch.py   cloud_topic:=/perception/red/points   velocity_scaling:=0.5 acceleration_scaling:=0.5   grasp_insertion_depth:=0.03
```
Allows the velocity and acceleration control along with the controlling the offset of the object from the gripper for better grasping. The launch file handles motion planning & Execution for whole robotic arm along with gripper pick up operation.

Set `rviz:=false` to use an existing RViz window. Starting this launch **does not move the arm automatically**.

`velocity_scaling:=0.5` and `acceleration_scaling:=0.5` **to increases the speed of execution**, by defaults scaling factor is 0.1.
To change the speed of execution in between the robot being executed, the command is:
```bash
ros2 param set /pick_node velocity_scaling 0.5
ros2 param set /pick_node acceleration_scaling 0.5
```

For this baseline, select a colour topic containing **one object**. The depth node combines all regions of the same colour; their combined mean would not represent a particular object if several are present.

In RViz, do use Fixed Frame `base_link`, planning group `arm`, and inspect the planned path. Add a Marker display for `/approach_node/target_marker` with transient-local durability to see the target.


### 6. Terminal 5 — request motion
```bash
ros2 service call /pick_node/plan_pick std_srvs/srv/Trigger '{}'
```
Planning the trajectory, for Arm + Gripper.

```bash
ros2 service call /pick_node/pick std_srvs/srv/Trigger '{}'
```
Execute motion request after planning.

```bash
ros2 service call /pick_node/cancel std_srvs/srv/Trigger '{}'
```
cancel the execution request.

Keep the nodes running until the action result arrives. Closing its terminal is not a reliable cancellation mechanism.


**Known limitation:**
- The Gazebo table, blocks, and apples are not automatically added to MoveIt’s planning scene. MoveIt can therefore plan through obstacles visible in Gazebo.
- SRDF disables several robot-link collision pairs using reason="Never". Those exclusions needs working upon it.
- Descent and lift use planned joint motions; they are not guaranteed straight-line movements.
- The carried object is represented by an approximate sphere. Its actual attachment, contact, and slipping are to be worked upon.
- The gripper’s closing motion has no force/contact feedback yet.

### Optional tools

**1. Inspect only the robot model** in a separate session, with Gazebo stopped:

```bash
ros2 launch roboarm_urdf_description display.launch.py
```

This uses the joint-state GUI for visual inspection, not Gazebo control. Do not run it alongside the simulation because it introduces another robot-state/joint-state source.

**2. Open RViz without a second robot_state_publisher node starts:**

```bash
rviz2 -d "$(ros2 pkg prefix --share roboarm_urdf_description)/rviz/rviz_config_display.rviz" \
  --ros-args -p use_sim_time:=true
```

**3. Tune HSV thresholds** instead of running segmentation:

```bash
ros2 run perception_roboarm hsvTracking_node --ros-args -p use_sim_time:=true
```

**4. Inspect the ROS connections:**

```bash
ros2 topic list
ros2 topic hz /camera/color/image_raw
ros2 topic info /perception/segmentation_2d --verbose
ros2 run tf2_ros tf2_echo base_link corrected_optical_frame
```


## MLOps for Model training:

**1. Data Collection**
***Terminal-1 (Start Gazebo along with all the five camera)***
``bash
ros2 launch roboarm_urdf_description gazebo.launch.py \
  enable_cameras:=true record_dataset:=false \
  image_width:=1280 image_height:=720
``
***Terminal-2 (Start Collecting images)***
```bash
python data_collection_pipeline/collect_gazebo.py
```
Press p to arm capture, then move the robot or change the scene. The collector saves RGB images and color instance PNGs under dataset/<sessionID>/raw_dataset/. It prints the session ID when capture starts. Wait for the collector to finish, or press q when you’re done collecting.

**Terminal-3 (Control robot joints using keyboard keys)**:
```bash
ros2 run roboarm_motion keyboard_teleop --ros-args -p use_sim_time:=true
```

https://github.com/user-attachments/assets/db317907-b733-436c-8279-a4aabdacac86

***2. Data Ingestion***
- Perform Raw Dataset analysis (Image level, Object Level)
- Perform Duplicates Handling
- Perform Resizing
```bash
python data_Ingestion_pipeline/run_ingestion.py --current
```

For direct `PointStamped` XYZ targets, see the [motion package guide](../src/roboarm_motion/README.md#send-xyz-directly).
