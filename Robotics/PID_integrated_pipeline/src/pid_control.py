
"""
pid_control.py

Thin wrapper around your Task10 PID controller and Task09 simulation.

Goals:
- Avoid touching Task10 code.
- Provide a stable API: move_to(x,y,z) and drop().
"""

from __future__ import annotations

import os
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Tuple, Optional

# ---- locate repo root (folder that contains task09_robotics_environment and task10_pid_controller) ----
THIS = Path(__file__).resolve()
REPO = THIS.parents[2]  # task12_13_integration_benchmarking_perfect/src -> .../repo_root (assumes placed in repo)

TASK09 = REPO / "task09_robotics_environment"
TASK10 = REPO / "task10_pid_controller" / "src"

if str(TASK09) not in sys.path:
    sys.path.insert(0, str(TASK09))
if str(TASK10) not in sys.path:
    sys.path.insert(0, str(TASK10))

# Import Simulation from Task09
from sim_class import Simulation  # type: ignore

# Import OT2PID + run_to_target from Task10.
# Your Task10 file name is ot2_pid_controller.py
from ot2_pid_controller import OT2PID, run_to_target  # type: ignore


@dataclass
class PIDMover:
    kp: Tuple[float, float, float] = (20.0, 20.0, 20.0)
    ki: Tuple[float, float, float] = (0.15, 0.15, 0.15)
    kd: Tuple[float, float, float] = (6.0, 6.0, 6.0)
    vel_limit: float = 0.6
    integral_limit: float = 0.15
    tol: float = 0.001
    settle_steps: int = 25
    max_steps: int = 5000
    dt_fixed: float = 1.0
    print_every: int = 60

    def __post_init__(self):
        self.sim = Simulation(num_agents=1)
        self.ctrl = OT2PID(self.kp, self.ki, self.kd, vel_limit=self.vel_limit, integral_limit=self.integral_limit)

    def reset(self):
        self.sim.reset(num_agents=1)

    def move_to_xyz(self, x: float, y: float, z: float) -> float:
        """Move tip to x,y,z. Returns final error (meters)."""
        target = (float(x), float(y), float(z))
        err, _log = run_to_target(
            self.sim,
            self.ctrl,
            target,
            tol=self.tol,
            settle_steps=self.settle_steps,
            max_steps=self.max_steps,
            dt_fixed=self.dt_fixed,
            print_every=self.print_every,
        )
        return float(err)

    def drop_once(self):
        """
        Trigger one droplet.
        In Task09 sim.run expects [vx,vy,vz,drop_flag] per agent.
        drop_flag=1 triggers a drop in the provided environment.
        """
        self.sim.run([[0.0, 0.0, 0.0, 1]])
        # let physics settle a bit
        for _ in range(30):
            self.sim.run([[0.0, 0.0, 0.0, 0]])
