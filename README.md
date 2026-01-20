# NPEC Automated Inoculation, Personal Archive

## Project purpose
This repository is a personal archive of an earlier computer vision and robotics project made for NPEC.

The goal was to automate parts of an inoculation workflow on petri dishes.
This helps NPEC by reducing manual handling, improving repeatability, and enabling consistent positioning for dispensing actions on biological samples.

The computer vision part detects and processes petri dish images and extracts plant related targets.
The robotics part moves an OT 2 style setup to those targets and executes motion control with PID, plus experiments and benchmarking.

## Repository status
This repository used to be organized by task folders.
It is now reorganized into two main folders and the task naming has been removed.

If someone tries to run the project as is, it will not work without changes.

## Why it will not run out of the box
- File paths and imports changed when folders were renamed and moved.
- Datasets are not included, or they are referenced from local paths.
- Trained model weights are not included, or they are referenced from local paths.
- Robotics code depends on hardware, calibration files, and a specific runtime environment.

## File structure
- Full_CV_Pipeline
  - Dataset preparation
  - Model Creation
  - Petri Detection and Extraction
  - Plant Instance Segmentation
  - CV_pipeline.ipynb
  - README.md
- Robotics
  - Full_PID_controller
  - PID_integrated_pipeline
  - Robotics_experiments
  - README.md

## Full_CV_Pipeline
See Full_CV_Pipeline/README.md for details on the vision steps and why each step is needed.

## Robotics
See Robotics/README.md for details on the motion control, integration steps, and why each step is needed.

## How to reuse this repository
- Use the code as a reference, not as a plug and play install.
- Start with Full_CV_Pipeline/CV_pipeline.ipynb to understand the vision flow and expected inputs and outputs.
- Then read Robotics/PID_integrated_pipeline to see how targets become motion commands.
- Replace all local paths with your own paths.
- Add your own datasets, weights, and calibration files.
- If you run on real hardware, validate limits and calibration before any autonomous motion.
