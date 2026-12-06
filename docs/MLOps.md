# MLOps for Yolo26n-seg Model training:

## **1. Data Collection**
**Terminal-1 (Start Gazebo along with all the five camera):**
``bash
ros2 launch roboarm_urdf_description gazebo.launch.py \
  enable_cameras:=true record_dataset:=false \
  image_width:=1280 image_height:=720
``
**Terminal-2 (Start Collecting images):**
```bash
python data_collection_pipeline/collect_gazebo.py
```
Press p to arm capture, then move the robot or change the scene. The collector saves RGB images and color instance PNGs under dataset/<sessionID>/raw_dataset/. It prints the session ID when capture starts. Wait for the collector to finish, or press q when you’re done collecting.

**Terminal-3 (Control robot joints using keyboard keys):**
```bash
ros2 run roboarm_motion keyboard_teleop --ros-args -p use_sim_time:=true
```

https://github.com/user-attachments/assets/db317907-b733-436c-8279-a4aabdacac86

## **2. Data Ingestion**
- Perform Raw Dataset analysis (Image level, Object Level)
- Perform Duplicates Handling
- Perform Resizing
```bash
python data_Ingestion_pipeline/run_ingestion.py --current
```

For direct `PointStamped` XYZ targets, see the [motion package guide](../src/roboarm_motion/README.md#send-xyz-directly).
