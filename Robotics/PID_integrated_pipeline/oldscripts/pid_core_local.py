import os
import sys
import math
from dataclasses import dataclass
from typing import Tuple, List


def _find_repo_root(start: str) -> str:
    p = os.path.abspath(start)
    while True:
        if os.path.isdir(os.path.join(p, "task09_robotics_environment")):
            return p
        parent = os.path.dirname(p)
        if parent == p:
            break
        p = parent
    raise FileNotFoundError("Could not find repo root containing task09_robotics_environment")


def _import_task09_simulation() -> None:
    here = os.path.dirname(__file__)
    repo_root = _find_repo_root(here)
    task09_dir = os.path.join(repo_root, "task09_robotics_environment")
    if task09_dir not in sys.path:
        sys.path.insert(0, task09_dir)

    os.chdir(task09_dir)

    global Simulation
    from sim_class import Simulation  # type: ignore


_import_task09_simulation()


def extract_xyz(state):
    if "robotId_1" in state:
        robot = state["robotId_1"]
    else:
        robot = state[next(iter(state.keys()))]
    p = robot["pipette_position"]
    return float(p[0]), float(p[1]), float(p[2])


def l2(a, b) -> float:
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


@dataclass
class PID:
    kp: float
    ki: float
    kd: float
    integral_limit: float = 0.15
    output_limit: float = 0.6

    def __post_init__(self):
        self.reset()

    def reset(self):
        self.i = 0.0
        self.prev_e = 0.0
        self.first = True

    def step(self, e: float, dt: float) -> float:
        self.i += e * dt
        if self.i > self.integral_limit:
            self.i = self.integral_limit
        if self.i < -self.integral_limit:
            self.i = -self.integral_limit

        if self.first:
            d = 0.0
            self.first = False
        else:
            d = (e - self.prev_e) / max(dt, 1e-9)

        self.prev_e = e

        u = self.kp * e + self.ki * self.i + self.kd * d
        if u > self.output_limit:
            u = self.output_limit
        if u < -self.output_limit:
            u = -self.output_limit
        return u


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
        return vx, vy, vz, (ex, ey, ez)


def run_to_target(
    sim,
    controller: OT2PID,
    target: Tuple[float, float, float],
    tol: float = 0.001,
    settle_steps: int = 25,
    max_steps: int = 5000,
    dt_fixed: float = 1.0,
    print_every: int = 50,
) -> Tuple[float, List[Tuple]]:
    controller.reset()
    state = sim.run([[0.0, 0.0, 0.0, 0]])
    pos = extract_xyz(state)

    within = 0
    log = []

    for step in range(max_steps):
        dt = dt_fixed
        vx, vy, vz, err = controller.action(pos, target, dt)
        state = sim.run([[vx, vy, vz, 0]])
        pos = extract_xyz(state)
        dist = l2(pos, target)

        if dist < tol:
            within += 1
        else:
            within = 0

        if step % print_every == 0:
            print(
                f"step={step:04d} cmd=({vx:+.3f},{vy:+.3f},{vz:+.3f}) "
                f"pos=({pos[0]:.4f},{pos[1]:.4f},{pos[2]:.4f}) "
                f"err=({err[0]:+.4f},{err[1]:+.4f},{err[2]:+.4f}) dist={dist:.6f}"
            )

        log.append((step, vx, vy, vz, pos[0], pos[1], pos[2], target[0], target[1], target[2], dist))

        if within >= settle_steps:
            break

    return dist, log
