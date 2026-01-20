import os
import sys
import time
import math

THIS_DIR = os.path.dirname(__file__)
TASK09_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "..", "task09_robotics_environment"))

if TASK09_DIR not in sys.path:
    sys.path.insert(0, TASK09_DIR)

textures_path = os.path.join(TASK09_DIR, "textures")
if not os.path.isdir(textures_path):
    raise FileNotFoundError("textures folder not found at: " + textures_path)

os.chdir(TASK09_DIR)
print("Task10 CWD set to:", os.getcwd())
print("Task10 textures exists:", os.path.isdir("textures"))

from sim_class import Simulation
from pid import PID

def extract_xyz(state):
    if "robotId_1" in state:
        robot = state["robotId_1"]
    else:
        robot = state[next(iter(state.keys()))]
    p = robot["pipette_position"]
    return float(p[0]), float(p[1]), float(p[2])

def l2(a, b):
    return math.sqrt(
        (a[0] - b[0]) ** 2 +
        (a[1] - b[1]) ** 2 +
        (a[2] - b[2]) ** 2
    )

class OT2PID:
    def __init__(self, kp, ki, kd, vel_limit=0.6, integral_limit=0.15):
        self.pid_x = PID(kp[0], ki[0], kd[0], integral_limit=integral_limit, output_limit=vel_limit)
        self.pid_y = PID(kp[1], ki[1], kd[1], integral_limit=integral_limit, output_limit=vel_limit)
        self.pid_z = PID(kp[2], ki[2], kd[2], integral_limit=integral_limit, output_limit=vel_limit)

    def reset(self):
        self.pid_x.reset()
        self.pid_y.reset()
        self.pid_z.reset()

    def action(self, pos, target, dt):
        ex = target[0] - pos[0]
        ey = target[1] - pos[1]
        ez = target[2] - pos[2]

        vx = self.pid_x.step(ex, dt)
        vy = self.pid_y.step(ey, dt)
        vz = self.pid_z.step(ez, dt)
        
        vz = max(min(vz, 0.25), -0.25)
        
        return vx, vy, vz, (ex, ey, ez)

def run_to_target(
    sim,
    controller,
    target,
    tol=0.0005,
    settle_steps=60,
    max_steps=15000,
    dt_fixed=1.0,
    print_every=10,
    sleep_s=0.0,
    log_every=5,
    return_trace=False,
):
    controller.reset()

    state = sim.run([[0.0, 0.0, 0.0, 0]])
    pos = extract_xyz(state)

    within = 0
    log = []

    err_trace_m = []

    prev_z = pos[2]
    z_stuck = 0

    for step in range(max_steps):
        dt = dt_fixed

        vx, vy, vz, err = controller.action(pos, target, dt)
        state = sim.run([[vx, vy, vz, 0]])
        pos = extract_xyz(state)

        if abs(pos[2] - prev_z) < 1e-6 and abs(vz) > 0.15:
            z_stuck += 1
        else:
            z_stuck = 0
        prev_z = pos[2]

        if z_stuck >= 200:
            print("Z stuck detected, target likely unreachable at this x,y")
            break

        dist = l2(pos, target)

        if step % log_every == 0:
            err_trace_m.append(float(dist))

        if dist < tol:
            within += 1
        else:
            within = 0

        if step % print_every == 0:
            print(
                f"step={step:04d} "
                f"cmd=({vx:+.3f},{vy:+.3f},{vz:+.3f}) "
                f"pos=({pos[0]:.4f},{pos[1]:.4f},{pos[2]:.4f}) "
                f"err=({err[0]:+.4f},{err[1]:+.4f},{err[2]:+.4f}) "
                f"dist={dist:.6f}"
            )

        log.append((step, vx, vy, vz, pos[0], pos[1], pos[2], target[0], target[1], target[2], dist))

        if within >= settle_steps:
            break
        if sleep_s > 0:
            time.sleep(sleep_s)

    if return_trace:
        return dist, log, err_trace_m
    return dist, log
