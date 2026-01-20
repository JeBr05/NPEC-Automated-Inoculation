# Task 10 – PID Controller

## Overview

This task implements a PID (Proportional–Integral–Derivative) controller for the Opentrons OT-2 digital twin.
The objective is to move the pipette tip accurately to arbitrary target positions within the robot’s work envelope.

A separate PID controller is implemented for each Cartesian axis (X, Y, Z).
The controller outputs velocity commands that are sent directly to the simulator.

## Objectives

- Design and implement a PID controller for robotic position control
- Control the OT-2 pipette using velocity commands
- Tune Kp, Ki, and Kd gains for stable and accurate motion
- Evaluate positioning accuracy against defined performance thresholds
- Demonstrate PID-controlled motion using visual evidence

## Work Envelope

The work envelope was determined in Task 9 by pushing the pipette to all boundary limits.

Measured bounds:

X axis  
xmin = -0.1870  
xmax =  0.2530  

Y axis  
ymin = -0.1705  
ymax =  0.2195  

Z axis  
zmin =  0.1195  
zmax =  0.2895  

During PID evaluation a conservative Z range was used to avoid unreachable configurations caused by robot geometry.
All evaluation targets lie safely within the reachable workspace.

## Controller Architecture

Three independent PID controllers are used:

- PID_x controls velocity in the X direction
- PID_y controls velocity in the Y direction
- PID_z controls velocity in the Z direction

At each simulation step:

- The current pipette position is read from the simulator
- Position error is computed as target minus current position
- Each PID controller converts its axis error into a velocity command
- Velocity outputs are clipped to prevent instability
- Commands are sent to the simulator

Z motion is handled separately with a higher velocity limit to compensate for slower vertical dynamics.

## Implementation

Source files are located in the src folder:

- pid.py  
- ot2_pid_controller.py  
- tune_pid.py  
- evaluate_pid.py  
- run_pid_demo.py  

## PID Tuning Strategy

The following tuning procedure was used:

1. Integral term disabled initially
2. Proportional gain increased until fast convergence was achieved
3. Derivative gain added to reduce overshoot and oscillations
4. A small integral term introduced to eliminate steady-state error
5. Velocity and integral limits applied to maintain stability
6. Gains validated across many random targets within the work envelope

## Final PID Gains

Final tuned gains used for evaluation:

X axis  
Kp = 20.0  
Ki = 0.15  
Kd = 6.0  

Y axis  
Kp = 20.0  
Ki = 0.15  
Kd = 6.0  

Z axis  
Kp = 20.0  
Ki = 0.15  
Kd = 6.0  

Velocity limits:

- X, Y: 0.10  
- Z: 0.25  

## Performance Evaluation

Evaluation was performed using randomly sampled target positions inside the safe work envelope.

Final results:

- Mean final error: 0.000289 m
- Worst final error: 0.000339 m

All evaluated targets achieved sub-millimetre accuracy.

### Client Requirements

- Error < 0.001 m (1 mm) → 7 points  
- 0.001 m ≤ error < 0.005 m → 5 points  
- 0.005 m ≤ error < 0.01 m → 3 points  
- Error ≥ 0.01 m → 0 points  

The implemented controller consistently meets the highest performance band.

## Visual Evidence

GIFs demonstrating PID-controlled motion are stored in:

task10_pid_controller/assets/

The GIFs show the simulator and terminal output simultaneously, with printed commands, positions, and errors visible during convergence.

## Key Observations

- The PID controller achieves stable and accurate convergence across the workspace
- Derivative control significantly reduces overshoot
- A small integral term is required to remove residual steady-state error
- Vertical motion requires higher velocity limits due to mechanical constraints
- Conservative Z bounds are necessary for reliable arbitrary positioning

## ILO Mapping

ILO 8.6B
