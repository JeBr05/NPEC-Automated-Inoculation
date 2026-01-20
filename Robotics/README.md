# Robotics Pipeline

## What this folder is for
This folder contains the robotics part of the NPEC automated inoculation project.

It takes target points from the computer vision pipeline and converts them into robot motion.
It also contains PID control logic and experiments used to validate accuracy and repeatability.

## Why the robotics pipeline is split into these parts
Robotics work is split because motion control, vision to robot integration, and experiments are different concerns.
Keeping them separated makes it easier to test and improve each part without breaking the others.

## Folder overview
- Full_PID_controller
- PID_integrated_pipeline
- Robotics_experiments

## Full_PID_controller
### Why this step is needed
- The robot needs stable control to reach targets accurately.
- PID control is a baseline approach that is easy to tune and compare against other controllers.
- Safety limits and saturation handling reduce the risk of unsafe motion.

### What you typically do here
- Implement PID loops for X, Y, and Z motion.
- Add constraints such as workspace bounds and safe Z heights.
- Tune gains using simulation or controlled runs.
- Log error over time to measure convergence and stability.

## PID_integrated_pipeline
### Why this step is needed
- Computer vision outputs are in image coordinates.
- The robot needs coordinates in its own coordinate system.
- You need calibration and transforms to map targets to reachable robot positions.

### What you typically do here
- Load target points from the CV output.
- Apply calibration and coordinate transforms.
- Plan approach and retreat motions, often using a safe Z height.
- Execute movement commands while logging position and error.

## Robotics_experiments
### Why this step is needed
- You need evidence that the system meets accuracy and speed goals.
- You need to compare controller settings and track regressions.
- You need repeatable benchmarks to guide improvements.

### What you typically do here
- Run repeated trials to measure drop location error.
- Record execution time per target and per run.
- Compare different PID gains or variants.
- Export plots and tables for reporting.

## What you need to run this on hardware
This repository does not include the full hardware setup.
To run on a real system you typically need:
- Hardware specific dependencies for the robot.
- Calibration files for camera to robot mapping.
- Verified workspace limits and a safe motion routine.
- A controlled test procedure before any automated dispensing.
