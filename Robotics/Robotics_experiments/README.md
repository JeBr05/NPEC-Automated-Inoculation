# Task 09 – Robotics Environment Interaction

## Overview

This task demonstrates interaction with a robotic simulation environment using the Opentrons OT 2 digital twin. The focus is on sending control commands, receiving state observations, and analysing the operational workspace of the robot.

All experiments are performed in simulation to allow safe and repeatable testing of robot behaviour.

## Objectives

- Interface with the OT 2 simulation environment
- Send velocity commands to the robot
- Observe and interpret robot state
- Demonstrate robot response to commands
- Determine the pipette work envelope
- Move the pipette to all eight workspace corners

## Environment Setup

### Software

- Python 3.x
- PyBullet based OT 2 digital twin

### Dependencies

- pybullet
- numpy

Install dependencies inside the y2b_tf environment:

pip install pybullet numpy

## Project Structure

- sim_class.py  
  Simulation interface used to communicate with the PyBullet environment.

- custom.urdf  
- ot_2_simulation_v6.urdf  
  URDF files describing the OT 2 robot model.

- meshes and textures  
  Visual and collision assets.

- run_demo.py  
  Script that controls the robot and moves the pipette to all workspace corners.

- assets/gif/corners.gif  
  Recorded evidence showing the pipette moving to all eight corners.

## Running the Code

Activate the environment:

conda activate y2b_tf

Navigate to the task directory:

cd task09_robotics_environment

Run the corner sweep demo:

python run_demo.py

## Simulation Interaction

### Control Commands

The robot is controlled using velocity commands applied at each simulation step.

Each action consists of:

- vx  
  Velocity in the x direction

- vy  
  Velocity in the y direction

- vz  
  Velocity in the z direction

- drop  
  Pipette drop command, not used in this task

### Observations

After each step, the simulator returns a state dictionary.  
The pipette position is extracted from:

state["robotId_1"]["pipette_position"]

This provides the current x, y, and z position of the pipette tip.

Printed observations include:

- Current command
- Current pipette position
- Clamp stability information

These prints are visible in the recorded GIF.

## Work Envelope Determination

### Method

The work envelope is determined by physically pushing the pipette into the simulator’s boundary constraints.

For each corner:

- One or more axes are commanded at constant velocity
- Motion continues until the simulator clamps the position
- A corner is considered reached once all relevant axes stop changing

This guarantees that the pipette reaches the true operational limits rather than an approximate target.

### Corner Order

The pipette is moved through the eight corners in the following order:

1. xmin ymin zmin
4. xmin ymax zmin
2. xmax ymin zmin
3. xmax ymax zmin
5. xmin ymin zmax
8. xmin ymax zmax
6. xmax ymin zmax
7. xmax ymax zmax

This order first traverses the bottom face of the workspace, then the top face.

## Work Envelope Results

The work envelope is defined by the minimum and maximum limits reached along each axis.

X range  
xmin = filled from output  
xmax = filled from output

Y range  
ymin = filled from output  
ymax = filled from output

Z range  
zmin = filled from output  
zmax = filled from output

All eight corner positions are reached by combining these limits.

## Key Findings

- The robot responds deterministically to velocity commands
- Workspace boundaries are enforced through position clamping
- The pipette can safely reach all eight corners of the workspace
- Vertical motion has a smaller visual range than horizontal motion
- Boundary interaction is stable and repeatable

## Evidence

Code:

- run_demo.py
- sim_class.py

GIF evidence:

- assets/gif/8Corners-Task-9.gif

The GIF shows the simulator.  
The pipet is visible while it moves to all 8 corners.
