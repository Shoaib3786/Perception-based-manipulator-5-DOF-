# Perception-based 5-DOF Manipulator

A personal robotics project exploring RGB-D perception, 3D localization and motion planning for robotic picking in simulation.

**ROS 2 Jazzy · Gazebo Harmonic · MoveIt 2 · Python · OpenCV · NumPy · PyTorch / Ultralytics (offline experiments)**

https://github.com/user-attachments/assets/59f17d8a-ea37-4d1c-9f52-54c49e8454e4

## What I built

- A custom 5-DOF arm (four revolute joints and one prismatic joint), with a separately controlled gripper and ros2_control integration.
- HSV-based segmentation and synchronized RGB-D back-projection to generate colour-specific 3D point clouds.
- A MoveIt 2 interface for target transformation, approach planning and service-triggered grasp-and-lift motion.
- A five-camera Gazebo setup for collecting images of coloured blocks and apples.

## System overview

```text
RGB image → HSV segmentation ─┐
Depth image + camera intrinsics ─┴→ 3D point cloud
                                    → TF2 (robot base frame)
                                    → MoveIt 2 → Arm + gripper
```

The current ROS pipeline uses HSV, not YOLO. A selected colour cloud should contain one object for meaningful target estimation.

## Dataset and model experiments

I analysed a 15,391-frame simulation session at 1280 × 720, including object scale, repeated observations and camera coverage. The analysis motivated a 640-pixel long-edge candidate and an initial YOLO26n-seg experiment using multiscale features.

The first model has substantial errors on green/yellow apples and pink boxes. I am investigating annotation consistency, scene-level splitting and segmentation quality before integrating the learned model into ROS 2. These are preliminary results, not a validated autonomous grasping system.

[Dataset analysis, architecture selection and initial results](docs/MLOps_Analysis_Report.md)

## Run the simulation

Ubuntu 24.04 with ROS 2 Jazzy, Gazebo Harmonic and MoveIt 2. Build the workspace first using the [setup guide](docs/SETUP_AND_USAGE.md).

In separate sourced terminals:

```bash
ros2 launch roboarm_urdf_description gazebo.launch.py image_width:=640 image_height:=480
ros2 run perception_roboarm segmentation_node --ros-args -p use_sim_time:=true
ros2 run perception_roboarm depth_node --ros-args -p use_sim_time:=true
ros2 launch roboarm_motion pick.launch.py cloud_topic:=/perception/red/points
```

Plan and inspect the trajectory before requesting execution. See the setup guide for service commands and known limitations.

## Documentation

| Guide | Contents |
| --- | --- |
| [Setup and usage](docs/SETUP_AND_USAGE.md) | Build, launch, dataset recording, motion commands and limitations |
| [ROS interfaces](docs/ROS_INTERFACES.md) | Package map, camera topics, perception messages and services |
| [Motion package](src/roboarm_motion/README.md) | MoveIt configuration and motion interface |
| [MLOps analysis](docs/MLOps_Analysis_Report.md) | Dataset characteristics, preprocessing decisions and initial model evaluation |
| [Development notes](docs/development-notes.md) | Earlier experiments and project history |

## Current limitations

The pick routine is experimental: collision-scene integration, contact feedback, reliable grasp selection and quantitative task evaluation remain incomplete. Learned instance segmentation has not yet been integrated into the ROS runtime.
