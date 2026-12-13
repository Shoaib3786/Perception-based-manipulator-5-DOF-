# Perception-based 5-DOF Manipulator

I developed a 5-DOF robotic arm from scratch in Gazebo to learn how visual perception, 3D object localization and motion planning can be combined for pick operations. I then implemented a simple segmentation using HSV tracker that segments object based on its color and have since moved towards building MLOps style CNN-based instance segmentation with YOLO26n-seg.

**ROS 2 Jazzy · Gazebo Harmonic · MoveIt 2 · Python · OpenCV · NumPy · Ultralytics**

https://github.com/user-attachments/assets/59f17d8a-ea37-4d1c-9f52-54c49e8454e4

## Documentation

| Guide | Contents |
| --- | --- |
| [Start Robot Segmentation & Moveit2 motion](docs/Segmentation&MoveIt2_commands.md) | Commands for starting the robot to perform HSV based RGB-D camera segmentation and pick operation in the existing scene|
| [ROS interfaces Info List](docs/ROS_INTERFACES.md) | List of all the Packages, topics, messages and services Used|
| [MoveIt2 motion implementation details](src/roboarm_motion/README.md) | Detail MoveIt configuration and motion interface|
| [MLOps Commands](docs/MLOps.md) | Commands to be used for performing Dataset collection & Analysis for Model Training|
| [MLOps analysis report](docs/MLOps_Analysis_Report.md) | Dataset analysis, preprocessing decisions, architecture reasoning and initial results|
| [Development notes](docs/development-notes.md) | Earlier experiments and project history|


## Phase 1 — Robot development and Perception Implementation using Simple segmentation technique called HSV color tracker

- Designed a 5-DOF manipulator with four revolute joints, one prismatic joint and a separately controlled gripper.
- Implemented HSV-based colour segmentation, synchronized RGB-D processing and 3D point cloud generation using camera intrinsics.
- Transformed object positions into the robot base frame using TF2 and connected perception to MoveIt 2 for approach planning and service-triggered grasp-and-lift motion.

The HSV implementation remains available as a working baseline for comparison with the learned perception pipeline later.

```text
RGB-D camera → HSV segmentation → Depth fusion → Object point cloud → TF2 → MoveIt 2 → Arm and gripper
```

### **Setup Commands**

1. Clone project & Install Necessary Packages: 
```bash
git clone https://github.com/Shoaib3786/Perception-based-manipulator-5-DOF-.git roboArm_rosws
cd roboArm_rosws
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-moveit
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
```
2. ROS2 build:
```bash
colcon build --symlink-install
```
3. Setup Terminal:
```bash
source install/setup.bash
```
4. Start Rviz2 and Gazebo:
```bash
ros2 launch roboarm_urdf_description gazebo.launch.py image_width:=640 image_height:=480
```

[Run the Segmentation & Perform Pick Motion](docs/Segmentation&MoveIt2_commands.md)

## Phase 2 — CNN-based instance segmentation and MLOps

I wanted to move beyond fixed HSV thresholds towards a perception model that learns object characteristics from data. Rather than directly selecting a pretrained model, I worked through dataset collection, analysis, data ingestion, architecture selection and initial model training.

<img width="1920" height="1920" alt="train_batch1" src="https://github.com/user-attachments/assets/0855eff7-0bbc-4c6f-88bd-21f69cdfddfe" />


```mermaid
flowchart TD
    A["Gazebo: 4 fixed cameras + wrist RGB-D camera"] --> B["Data Collection RGB images and segmentation masks"]
    B --> C["Raw dataset analysis"]
    C --> D["Data ingestion and processing"]
    D --> E["Model architecture and input resolution selection"]
    E --> F["YOLO26n-seg training"]
    F --> G["Model evaluation"]
    G --> H["Next: ROS 2 model integration and 3D grasp evaluation"]
```

| Stage | Work carried out |
| --- | --- |
| Data collection | Five-camera simulation setup, with three apple colours and three coloured blocks. |
| Dataset analysis | Analysed a session of 15,391 frames at 1280 × 720: camera and class distributions, duplicates, object scale, texture, mask geometry and spatial distribution. |
| Data ingestion | Worked on image-mask preparation, exact and near-duplicate handling, dataset splitting and segmentation labels. |
| Model selection | Considered a 640-pixel long edge based on object-size projections and selected YOLO26n-seg as a lightweight multiscale candidate. Investigated cumulative strides, FPN/PAN feature fusion and receptive fields. |
| Training and evaluation | Fine-tuned the instance segmentation model and evaluated the initial predictions using a normalized confusion matrix. |

**Key findings:** 12,842 frames were flagged as potential near duplicates. The object-scale analysis suggested that smaller corner-camera objects need finer feature representations. The initial model also revealed class confusion between green and yellow apples, motivating further data and model evaluation.

[MLOps Commands](docs/MLOps.md) 

[**Read the dataset analysis, preprocessing, model-selection reasoning and training results**](docs/MLOps_Analysis_Report.md)

## Phase 3 — Learned Yolo model integration (Ongoing work)

The next step is to integrate the trained segmentation model into the existing ROS 2 pipeline, mapping predicted masks back to the original RGB-D frame for 3D localization.

```text
RGB image → YOLO26n-seg → Instance masks + Aligned depth and camera intrinsics → Object point clouds → TF2 → MoveIt2
```

The learned model has been trained and evaluated offline; it is not yet integrated into the ROS runtime. I am also working towards reliable scene-level validation, collision-aware planning and quantitative grasp evaluation.
