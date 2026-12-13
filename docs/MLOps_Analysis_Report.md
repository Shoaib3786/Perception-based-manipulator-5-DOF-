# RoboArm Raw Dataset Analysis

Session: `sessionID_2026-11-17_12-00-00`

This report documents the analysis of raw Gazebo RGB images and segmentation masks before selecting an instance segmentation model for robotic picking.

## 1. Overview

| Property | Value |
| --- | --- |
| Session images | 15,391 |
| Overview count in original report | 21,120 |
| Dataset categories | 7 (six foreground classes and background-only images) |
| Capture resolution | 1280 × 720 |
| Aspect ratio | 16:9 |
| Cameras | Four fixed table cameras and one TCP-mounted camera (camera5) |

| Manifest class ID | Category | Class-presence count |
| ---: | --- | ---: |
| 0 | Background_images | 1,562 |
| 1 | Pink_box | 3,591 |
| 2 | Yellow_apple | 3,468 |
| 3 | Red_apple | 3,339 |
| 4 | Green_box | 3,140 |
| 5 | Purple_box | 2,864 |
| 6 | Green_apple | 3,156 |

The class counts sum to 21,120, whereas the session contains 15,391 frames. Multi-class frames may contribute to several categories; the precise scope of the overview count needs manifest verification. Background-only images are zero-object examples, not an additional foreground prediction class.

The source report references `dataset_analysis/sessionID_2026-11-17_12-00-00/raw_dataset_analysis/` and `data_Ingestion_pipeline/raw_dataAnalysis.py` in the analysis workspace; these are not currently tracked in this ROS repository.

## Figure 1 — Image distributions

![ Figure 1 — Camera and class distributions ](figure-1-image-distributions.png)

**Why I measured it.** To understand the distribution of frames by class ID and camera.

| Camera | Frames |
| --- | ---: |
| Camera5 (wrist) | 9,161 |
| Camera3 | 1,627 |
| Camera4 | 1,617 |
| Cameras1 and 2 combined (derived) | 2,986 |

Camera5 supplies all 1,562 background-only frames. The focus-camera plots show a common resolution of 1280 × 720 and aspect ratio of 16:9.

**What I would do with the raw data.** Keep background frames as valid zero-object examples. Check camera and class distributions jointly when creating splits and keep related scenes together.

## Figure 2 — Duplicate and camera distributions

![ Figure 2 — Duplicate and camera distributions ](figure-2-duplicate-distributions.png)

**Why I measured it.** Since I collected images from five cameras, repeated views are likely. Identical or nearly identical observations across training, validation and test splits can cause data leakage and misleading evaluation results. Excessive redundancy also reduces the useful diversity of the training data.

For exact-pair matching, I use SHA-256 on both the encoded RGB and mask files. For near matches, recent frames with the same class set and original dimensions are compared on aspect-ratio-preserving 320-pixel thumbnails. RGB similarity, at least 0.90 mask IoU and foreground/background similarity help avoid matches caused by static backgrounds alone.

**What the graph shows.** The exact-pair panels show zero matching file pairs after earlier duplicate removal. The same-camera comparison flags 12,842 frames (83.4% of the session).

| Camera | Flagged frames | Proposed retention rate |
| --- | ---: | ---: |
| Camera5 | 7,624 | 40% |
| Camera4 | 1,454 | 30% |
| Camera3 | 1,497 | 30% |
| Camera1 and 2 combined (derived) | 2,267 | 15% each |

The class panel is a separate comparison grouped by class set; a multi-class candidate may be counted more than once. All camera comparisons share the same 16:9 format.

**What I would do with the raw data.** Review matched pairs for object position, colour and appearance variation. Group related observations across cameras before splitting. Rather than discarding all flagged frames, retain representative and diverse samples with greater priority for cameras 5, 4 and 3 because of their relevance to picking and their object sizes.

The percentages are proposed independent retention rates, not experimentally validated proportions of the final dataset. I would cluster related samples by camera and class set, inspect distances from the feature centroid and select diverse observations while also considering pairwise distances and image/annotation quality. This avoids keeping only outliers or several similar extreme samples.

## Figure 3 — Resolution by class

![ Figure 3 — Image resolution by class ](figure-3-resolution-by-class.png)

**Why I measured it.** To check whether particular classes are associated with different image dimensions and might be affected differently during preprocessing.

Every class in the focus-camera graph belongs to the same 1280 × 720 series. Taller bars indicate more class-presence observations, not higher resolution. The manifest contains 3,591 pink-box and 2,864 purple-box observations across all cameras.

## Figure 5 — Object characteristics

![ Figure 5 — Object area, shape and resize projections ](figure-5-object-characteristics.png)

**Why I measured it.** Object area, relative area, bounding-box aspect ratio, projected short-side distributions and foreground Laplacian variance help me estimate how much spatial and appearance information is available. The aim is to select a candidate input resolution that reduces computation without significantly losing object boundaries or useful surrounding context.

This informs two decisions: full-frame rescaling versus workspace cropping, and model architecture selection. Strided operations reduce feature-map spatial resolution; smaller objects may become coarsely represented. I therefore want to examine cumulative strides, multiscale fusion and native mask resolution rather than choose a model only by popularity.

**What the graph shows.**

| Camera / object | P10 short side at 320 | At 640 | At 960 |
| --- | ---: | ---: | ---: |
| Camera3 green apple | 16.5 px | 33 px | 49.5 px |
| Camera4 red apple | 16.5 px | 33 px | 49.5 px |
| Camera5 yellow apple | 26.25 px | 52.5 px | 78.75 px |

The wrist-camera yellow apple has a median short side of 97 pixels at 640. Camera5 has wider object-scale distributions than the fixed cameras. The 19,558 area observations are class-area estimates, not independently measured instances; geometry was skipped in 1,147 cases where a binary mask could not reliably associate shape with an individual object.

**What I would do with the raw data.** Start with 640 pixels on the long edge, preserving aspect ratio (1280 × 720 becomes 640 × 360 before padding). Apply identical spatial transformations to RGB and masks, using nearest-neighbour interpolation for discrete IDs. Inspect the smallest objects and compare 960 using the same validation split if necessary. Measure segmentation by camera and size, boundary quality and 3D localization error. Keep original RGB-D measurements for depth fusion.

For an object with a 33-pixel short side, approximate spatial coverage is object size divided by cumulative stride:

| Stride | Feature-map intervals |
| ---: | ---: |
| 4 | 8.25 |
| 8 | 4.125 |
| 16 | 2.0625 |
| 32 | 1.03125 |

These are spatial estimates, not a hard detection threshold. They motivate finer feature maps and multiscale fusion.

## Figure 6 — Object positions

![ Figure 6 — Object-position heatmaps ](figure-6-object-positions.png)

**Why I measured it.** I divide each image into a 20 × 20 grid and count measurable mask centres. This shows spatial coverage and helps evaluate whether cropping can preserve object details better than downsampling.

**What the graph shows.** Rows correspond to cameras and columns to object classes. Bright cells indicate more observations. Camera3 green-apple observations peak slightly above and left of centre, while camera5 peaks near the bottom centre. Fixed-camera observations are concentrated in small regions, whereas the wrist view is more varied. The heatmaps include only frames with measurable individual geometry.

A workspace crop is worth investigating for fixed cameras, provided it includes whole objects and necessary context. The concentrated positions also motivate evaluation on unseen placements.

## Dataset processing

I worked through dataset ingestion and preprocessing before the initial YOLO26n-seg training run. The workflow includes exact/near-duplicate handling, dataset splitting and aspect-ratio-preserving resizing. The proposed camera-priority retention strategy and improved scene-grouped splits still need controlled evaluation.

## Architecture selection — YOLO26n-seg

My requirements are multiscale feature extraction for smaller objects and access to relevant surrounding information.

**Multiscale features.** At a 640-pixel long edge, the smaller corner-camera apples have a projected P10 short side of 33 pixels. YOLO26's prediction strides of 8, 16 and 32 correspond to approximate spatial coverage of 4.125, 2.0625 and 1.03125 feature-map intervals. Relying only on deeper features could make precise localization and mask reconstruction challenging. The FPN/PAN-style neck combines finer spatial features with deeper semantic information.

**Receptive field.** SPPF and C2PSA support broader contextual feature extraction. This provides a reason to consider the architecture, but does not guarantee that the model learns useful background information rather than shortcuts.

**Segmentation and efficiency.** The nano variant is an initial lightweight candidate for a simulation pipeline that also runs ROS 2, Gazebo and motion planning. The architecture and resolution are hypotheses to validate, not evidence that the model is already optimal.

## Initial training results

![ Normalized YOLO26n-seg confusion matrix ](confusion-matrix.png)

The normalized confusion matrix is organized with true classes as columns and predicted classes as rows. These diagonal matching rates are not mask IoU or mAP.

| Class | Correctly matched | Main problem |
| --- | ---: | --- |
| Red apple | 100% | Few apparent classification problems |
| Green box | 82% | 14% missed |
| Purple box | 73% | 16% classified as pink boxes |
| Pink box | 56% | 41% missed |
| Yellow apple | 12% | 71% missed; 17% classified as green apples |
| Green apple | 7% | 92% classified as yellow apples |

### Inference results
<img width="1920" height="1920" alt="train_batch1" src="https://github.com/user-attachments/assets/0855eff7-0bbc-4c6f-88bd-21f69cdfddfe" />

<img width="1920" height="1920" alt="train_batch2" src="https://github.com/user-attachments/assets/bbe285ab-c486-41fb-95f9-1297ae72891b" />

## Limitations and next steps

1. The report identifies possible data leakage, since I performed handling & retaining of duplicates and then performing train, test split. Thus its required to investigate over the issue of Green apple, yellow apple and pink-box failures by first checking the class distribution after handling the duplicates and then investigating their class labels and their associated images.

2. Model couldn't able to train on local system, hence there is hardware limitation of choosing and training the model for my local system, but did performed training on cloud (uploaded the .pynb file)

3. For the model to retain its past learning, its important to retain some old dataset along with the new ones, but in our implementation we didn't performed that part.

*Figure numbering follows the original analysis report. Figures are referenced through relative paths under `docs/`.*
