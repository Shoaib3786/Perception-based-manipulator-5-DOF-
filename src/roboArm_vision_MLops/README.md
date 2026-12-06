# RoboArm vision MLOps

Computer-vision pipeline within the RoboArm ROS 2 workspace.

## Environment

```bash
source ~/ros2_projects/roboArm_rosws/scripts/setup-venv.bash
```

<<<<<<< Updated upstream
`.venv` links to the existing RoboArm environment at `~/py_venv/ros2_roboArm_pyvenv`. There was no virtual environment directly inside the ROS workspace. This reuses the environment already used for RoboArm, including its ROS system packages and inherited ROS paths. NumPy is kept below 2 and OpenCV below 4.12 to preserve compatibility with existing ROS binary packages.
=======
This loads ROS 2 Jazzy, the RoboArm workspace overlay, and the shared Python
environment at `~/py_venv/ros2_roboArm_pyvenv`.
>>>>>>> Stashed changes


## Capture layout

```text
dataset/
└── <sessionID>/
    └── raw_dataset/
        ├── images/
        ├── instance_labels/
        └── manifest.jsonl
```

**Terminal-1 Gazebo starts with all 5-camera**
```bash
ros2 launch roboarm_urdf_description gazebo.launch.py enable_cameras:=true record_dataset:=false image_width:=1280 image_height:=720
```

**Terminal-2 Start Images collection:**
```bash
python collect_gazebo.py
```

Run `raw_dataAnalysis.py` before `process_data_duplicates.py` in
`data_Ingestion_pipeline/`. Each session's `nearduplicates_data/` contains
`flagged_nearduplicates_data.jsonl` and
`after_nearduplicatesProcess_combined_dataset.jsonl`. Both indexes reference
original image–mask pairs by absolute path. The processor keeps all flagged
background pairs and applies the configured camera retention rates to flagged
foreground pairs. Its reports go under
`dataset_analysis/<sessionID>/processed_nearduplicates_analysis/`.
Use `raw_dataAnalysis.py --processed` to audit the combined index again.

## Dataset class IDs

The collection config uses Gazebo's native class IDs.

| ID | Class |
| --- | --- |
| 0 | Background_images |
| 1 | Pink_box |
| 2 | Yellow_apple |
| 3 | Red_apple |
| 4 | Green_box |
| 5 | Purple_box |
| 6 | Green_apple |

For new sessions, `raw_dataset/instance_labels/` contains one color-readable
16-bit PNG per RGB image. The upper byte of each RGB channel supplies the
display color. The lower bytes store instance ID low byte, instance ID high
byte, and class ID in RGB order. Class zero is background. Read with
`cv2.IMREAD_UNCHANGED` to preserve the IDs. The manifest records the encoding,
classes and visible instance pixel counts.

## YOLO data ingestion

From the project directory, run the full ingestion pipeline with the existing
RoboArm Python environment.

```bash
~/py_venv/ros2_roboArm_pyvenv/bin/python data_Ingestion_pipeline/run_ingestion.py
```

To ingest only the newest session with saved pairs, wait for the collector
to exit and run:

```bash
~/py_venv/ros2_roboArm_pyvenv/bin/python data_Ingestion_pipeline/run_ingestion.py --current
```

With no session selection argument, the command processes all sessions with
a raw manifest. Repeat
`--session SESSION_ID` to select specific sessions. For each session the
runner performs raw analysis, duplicate selection and a processed audit, then
resizes the retained RGB images and labels to a 640-pixel long edge without
changing aspect ratio. After all selected sessions succeed, it builds
train, validation and test splits together, keeping related frames in one split.
The command stops on any failed stage. A selection with too few independent
groups for three meaningful splits fails instead of splitting related frames.

The training export has one configuration shared by all session splits.

```text
model_dataset/
├── data.yaml
└── <sessionID>/
    ├── images/{train,val,test}/
    └── labels/{train,val,test}/
```

A successful run refreshes the export as a unit. When you select specific
sessions, previously published sessions are included in the combined split.
Split membership can change when the export is rebuilt. The instance PNGs
stay with their raw and resized datasets. The exporter
uses the numeric class and instance IDs to create one YOLO polygon row per
object. A background-only image has zero polygon rows and no TXT file.
YOLO IDs 0–5 correspond to Gazebo foreground IDs 1–6.

The training launcher uses `model_dataset/data.yaml` by default.

```bash
~/py_venv/ros2_roboArm_pyvenv/bin/python model_Training_pipeline/yolo26n-seg.py
```

To rebuild only the YOLO export from already resized data, run
`data_Ingestion_pipeline/prepare_training_dataset.py`. To rerun the retained-set
audit, use `data_Ingestion_pipeline/raw_dataAnalysis.py --processed`.

### Instance label provenance

Raw analysis reads packed IDs to measure area, bounds and centroids
separately for visible instances, including same-class objects in one frame.
Image-quality and near-duplicate calculations derive a binary foreground
silhouette in memory. Resizing preserves packed IDs with nearest-neighbor
sampling. YOLO export converts each resized instance region to its polygon.

The active raw and resized datasets use a single color instance PNG per image.
Historical HSV-derived maps remain estimates. Foreground pixels without an
assigned class use reserved ID 255. They contribute to silhouette and
coverage checks and are excluded from YOLO polygons. Imports of historical
sessions with separate binary masks remain supported.

### Verify older sessions before cleanup

A historical session has a binary mask and a separate numeric instance PNG
for each image. To test conversion without changing those files, stage an
independent dataset outside the source dataset.

```bash
~/py_venv/ros2_roboArm_pyvenv/bin/python data_Ingestion_pipeline/stage_instance_migration.py \
  --output /path/to/staged_dataset
```

The staging command checks the RGB bytes, class and instance ID round trip,
and the complete foreground silhouette before publishing the copy. Existing
raw files, reports, indexes and training splits stay in place. To test
ingestion on the staged copy, use an analysis config with `dataset_dir2`
pointing to the staged directory and `analysis_dir` pointing to a fresh reports
directory. Use a separate `--output` for the staged YOLO export.
