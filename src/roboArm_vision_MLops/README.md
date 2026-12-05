# RoboArm vision MLOps

Computer-vision pipeline within the RoboArm ROS 2 workspace.

## Environment

```bash
source ~/ros2_projects/roboArm_rosws/src/roboArm_vision_MLops/activate.sh
```

`.venv` links to the existing RoboArm environment at `~/py_venv/ros2_roboArm_pyvenv`. There was no virtual environment directly inside the ROS workspace. This reuses the environment already used for RoboArm, including its ROS system packages and inherited ROS paths. NumPy is kept below 2 and OpenCV below 4.12 to preserve compatibility with existing ROS binary packages. PyTorch/torchvision use CPU wheels; no GPU training configuration has been made. See https://docs.pytorch.org/get-started/locally/ .

Installed libraries and versions are recorded in `requirements.txt`. `requirents.txt` provides the requested alternate spelling. `glob`, `pathlib`, `json`, `datetime` and `zoneinfo` are Python standard-library modules and require no pip package.

## Capture layout

```text
dataset/
└── <sessionID>/
    └── raw_dataset/
        ├── images/
        ├── annotation_masks/
        ├── instance_labels/
        ├── label_previews/
        └── manifest.jsonl
```

Press `p` to arm collection. Each detected joint or visible scene change can
save up to five synchronized pairs per camera, or 25 pairs across five cameras.
The per-camera session limits still apply. Press `q` to stop collecting.

Run `raw_dataAnalysis.py` before `process_data_duplicates.py` in
`data_Ingestion_pipeline/`. Each session's `nearduplicates_data/` contains
`flagged_nearduplicates_data.jsonl` and
`after_nearduplicatesProcess_combined_dataset.jsonl`. Both indexes reference
original image–mask pairs by absolute path. The processor keeps all flagged
background pairs and applies the configured camera retention rates to flagged
foreground pairs. Its reports go under
`dataset_analysis/<sessionID>/processed_nearduplicates_analysis/`.
Use `raw_data_analysis.py --processed` to audit the combined index again.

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

Each matching PNG is the binary mask derived from Gazebo's instance label
stream. Object pixels are white (`255`) and background pixels are black (`0`).
A frame with no visible labeled object has an all-black mask.

## Segmentation training datasets

Run `data_Ingestion_pipeline/prepare_training_dataset.py --instance` after the
640-pixel resize export. The six-class export uses shared train, validation and
test splits for YOLO, U-Net and Mask R-CNN. The exporter requires an empty
destination.

Use `model_Fit_dataset/data.yaml` for six-class YOLO segmentation training.
Each session under `model_Fit_dataset/instance_segmentation/` also has its own
`data.yaml`. The `binary_foreground/` export contains the one-class baseline.
YOLO background-only images have no matching TXT file. In COCO they are listed
under `images` and have no corresponding instances in `annotations`.

### Six-class instance training

Future Gazebo captures save a lossless instance PNG in
`raw_dataset/instance_labels/` with the same stem as the image and binary mask.
Its PNG RGB byte order is instance low byte, instance high byte, class ID.
The manifest records the file and its source. Open the corresponding
`label_previews/` PNG to see object colors on black. The numeric PNG stores
IDs that can appear almost black in an image viewer. Do not use the preview
as a training target. Colors are configured in `collection.yaml`.
Run `data_Ingestion_pipeline/label_visualization.py` to refresh previews for
existing sessions and audit unexpected black maps.

`backfill_instance_labels.py` reconstructs estimated maps for existing sessions.
It uses the original silhouette and known class for single-class frames, and
the legacy HSV thresholds inside the silhouette for mixed-class frames.
Run `process_data_rescaling.py --labels-only` to add maps to already resized
pairs. The regular rescaler preserves label IDs with nearest-neighbor
interpolation whenever the combined index includes a label-map path.

Run `prepare_training_dataset.py --instance` to generate the six-class
dataset under `model_Fit_dataset/instance_segmentation/`. YOLO IDs 0–5
correspond to Gazebo foreground IDs 1–6. COCO and Mask R-CNN retain IDs 1–6.
Semantic U-Net uses IDs 0–6 and value 255 for ignored pixels. Use
`UNetDataset(root, split, semantic=True)` with cross-entropy and
`ignore_index=255`. Set Mask R-CNN to seven classes including background.

The exporter excludes estimated masks with a missing expected class, less than
90% foreground coverage, or instance counts that disagree with saved Gazebo
counts when available. Each training row records its annotation
source. HSV estimates cannot separate touching same-class objects reliably.
Use simulator-labeled data for definitive instance and class evaluation.
