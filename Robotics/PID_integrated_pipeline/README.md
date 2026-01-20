# Task 13 Performance Benchmarking and System Evaluation

## Scope
This folder contains Task 12 integration and Task 13 benchmarking for the CV plus PID pipeline.

I used the PID controller for benchmarking.  
I started an RL approach in Task 11, but training did not finish in time and I did not end up with a reliable saved model.  
For that reason, RL results are not included here.

## System under test
1. Computer vision detects root tip pixels in a plate image
2. A calibration transform maps pixel coordinates to robot XY coordinates
3. The PID controller moves the OT 2 pipette tip to each target
4. A single drop command is executed at the target position

Assumption used for benchmarking  
In the OT 2 twin, the droplet is spawned at the pipette tip, so drop location error is measured as the pipette tip position error at the moment the drop command is sent.

## Files
1. Integrated pipeline demo  
`task12_13_integration_benchmarking/src/full_integration_demo.py`

2. CV root tip detection  
`task12_13_integration_benchmarking/src/cv_detection.py`

3. Pixel to robot coordinate mapping  
`task12_13_integration_benchmarking/src/coordinate_transformer.py`

4. PID motion and drop wrapper  
`task12_13_integration_benchmarking/src/pid_runner.py`

5. Benchmarking runner  
`task12_13_integration_benchmarking/src/benchmark_pid.py`

Calibration data  
`task12_13_integration_benchmarking/assets/calibration`

Debug outputs  
`task12_13_integration_benchmarking/assets/debug`

## Benchmark questions
1. Accuracy  
How close is each drop to the target root tip position

2. Speed  
How long does it take to reach a target and execute a drop

3. Reliability  
How often does the controller reach the tolerance within the step limit

## Metrics
1. Drop error in meters  
Euclidean distance between target XYZ and pipette XYZ at the drop step

2. Mean error  
Mean of per target drop errors over all targets

3. Worst error  
Maximum of per target drop errors over all targets

4. Success rate  
Fraction of targets with error below 0.001 m

5. Execution time  
Time per target and total time per plate

## Benchmark protocol
1. Select one fixed plate image
2. Detect 5 root tips in pixel coordinates
3. Map the 5 pixel coordinates to robot XY targets using the calibration points file
4. For each target
   1. Move to safe Z height above the plate
   2. Move down to plate surface Z
   3. When the controller is within tolerance for the settle window, execute exactly one drop
   4. Record pipette position at drop time
   5. Compute error and record execution time
5. Aggregate results across all targets
6. Save a debug overlay image showing detected tips and evaluated drop points

## PID controller configuration
Final tuned gains from Task 10  
* Kp equals 20.0 for X, Y, Z  
* Ki equals 0.15 for X, Y, Z  
* Kd equals 6.0 for X, Y, Z  

Controller settings used in evaluation  
* Velocity limit equals 0.6  
* Integral limit equals 0.15  
* Tolerance equals 0.0005 m for settling  
* Settle steps equals 25  

## Results

### Controller only accuracy, Task 10 evaluation
These results are from the PID evaluation run used to choose final gains.

* Mean error equals 0.000289 m  
* Worst error equals 0.000339 m  
* Mean points equals 7.00  
* Final gains  
  * Kp equals (20.0, 20.0, 20.0)  
  * Ki equals (0.15, 0.15, 0.15)  
  * Kd equals (6.0, 6.0, 6.0)  

This satisfies the client requirement of error below 0.001 m for maximum points.

### Integrated system accuracy, Task 12 plus Task 13
Overall accuracy depends on two parts:
1. CV accuracy, pixel root tip location quality
2. Calibration quality, pixel to robot mapping

The benchmark script reports per target drop errors and aggregates.  
Run the benchmarking script and paste the printed summary here.

Template to paste:
1. Plate image used
2. Calibration file used
3. Mean drop error
4. Worst drop error
5. Success rate below 0.001 m
6. Mean time per target
7. Total time for 5 drops

### Visualizations produced
1. tips overlay image  
Detected root tips drawn on the selected plate image

2. drops overlay image  
Detected root tips and final drop locations drawn together

3. error summary csv  
Per target errors and timing for plotting in a notebook if needed

## Limitations observed
1. Tip detection can be biased by condensation, reflections, and plate rim artifacts
2. Calibration accuracy dominates when using only 4 corner points
3. Z surface height must be set correctly, otherwise the drop can occur too high
4. Simulation randomness and physics step rate can change timing

## Actionable recommendations
1. Improve calibration  
Use more than 4 points and fit a homography or a full affine model

2. Detect the plate boundary automatically  
Use circle detection or contour detection to crop the plate consistently

3. Use the CV model output from Task 8 directly  
If you have a segmentation mask, compute the bottommost pixel per plant from that mask

4. Add a simple sanity filter for tips  
Reject tips too close to the plate rim and tips that are inside condensation regions

5. Add a final approach step  
Move to safe Z, then to target XY, then descend to surface Z, then drop

6. Log everything  
Save a csv with target XY, final XY, error, and time per target for fast debugging

## RL note
I planned to benchmark RL compared with PID.  
Training on my setup did not complete in time and I did not obtain stable saved weights.  
So I benchmarked PID only.  
The benchmarking code structure can be reused for RL later by swapping the controller wrapper.

## Evidence checklist
1. Link to this README  
`task12_13_integration_benchmarking/README.md`

2. Link to integrated PID code  
`task12_13_integration_benchmarking/src/full_integration_demo.py`

3. Link to RL code  
`task11_rl_controller\train_rl.py`

4. Link to benchmarking code  
`task12_13_integration_benchmarking/src/benchmark_pid.py`
