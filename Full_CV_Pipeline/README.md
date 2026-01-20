# Full CV Pipeline

## What this folder is for
This folder contains the full computer vision workflow that was developed for NPEC.
The output of this pipeline is a set of target points that can be used by the robotics pipeline.

Typical targets are points on or near plant structures in a petri dish.
These targets are used to guide an automated inoculation or dispensing action.

## Why the CV pipeline is split into these steps
The pipeline is separated because each step solves a different problem and reduces error for the next step.
You need reliable intermediate outputs before you can trust final target locations.

## Folder overview
- Dataset preparation
- Model Creation
- Petri Detection and Extraction
- Plant Instance Segmentation
- CV_pipeline.ipynb

## Dataset preparation
### Why this step is needed
- You need consistent training and validation data to build models that generalize.
- You need labels, splits, and preprocessing that match how inference will be done later.
- You reduce bias and leakage by controlling how images are split and augmented.

### What you typically do here
- Collect and organize raw images.
- Create train, validation, and test splits.
- Apply preprocessing and augmentation steps.
- Export datasets in the format expected by training and inference code.

## Model Creation
### Why this step is needed
- The segmentation and detection steps depend on trained models.
- You need a reproducible setup for training runs and evaluation.
- You need metrics and saved checkpoints to compare versions and choose a final model.

### What you typically do here
- Train models used later in the pipeline.
- Store configs and hyperparameters.
- Evaluate performance on a held out set.
- Export model weights for inference.

## Petri Detection and Extraction
### Why this step is needed
- The raw image often contains background, lighting variation, and perspective differences.
- If you do segmentation on the full image, you waste compute and increase false positives.
- Cropping to the petri dish makes later steps more stable and repeatable.

### What you typically do here
- Detect the petri dish boundary.
- Crop the region of interest.
- Normalize orientation or scale if needed.
- Produce a standardized image for segmentation.

## Plant Instance Segmentation
### Why this step is needed
- You need to isolate plant structures from the background.
- You need instance level masks if you want per plant targets instead of one combined blob.
- Post processing is required to convert masks into clean geometry and usable target points.

### What you typically do here
- Run segmentation inference on the extracted petri region.
- Clean masks using morphology and filtering.
- Compute target points from masks, for example root tips or centroids.
- Output targets in a format the robotics pipeline can consume.

## CV_pipeline.ipynb
### Why this step is needed
- It ties the full workflow together in one place.
- It makes it easier to reproduce the end to end result and inspect intermediate outputs.
- It shows how outputs from one folder are used by the next folder.

### What you typically do here
- Run the full pipeline on a sample image set.
- Visualize detections, masks, and target points.
- Export final targets for the robotics integration.

## Output expected by robotics
The robotics pipeline typically needs:
- Target coordinates in a consistent image coordinate system.
- A known mapping from image space to robot space, handled in the robotics integration.
- Optional metadata such as confidence scores or quality flags.
