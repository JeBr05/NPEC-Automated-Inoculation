import time
from .pid_core_local import Simulation, OT2PID, run_to_target

ZMIN, ZMAX = 0.1195, 0.2895


class PIDInoculator:
    def __init__(
        self,
        safe_height: float,
        surface_height: float,
        kp=(20.0, 20.0, 20.0),
        ki=(0.15, 0.15, 0.15),
        kd=(6.0, 6.0, 6.0),
    ):
        self.sim = Simulation(num_agents=1)
        self.controller = OT2PID(kp, ki, kd, vel_limit=0.6, integral_limit=0.15)
        self.safe_height = float(safe_height)
        self.surface_height = float(surface_height)

    def move_to(self, x: float, y: float, z: float) -> float:
        zc = max(ZMIN, min(ZMAX, float(z)))
        err, _ = run_to_target(
            self.sim,
            self.controller,
            (float(x), float(y), zc),
            tol=0.001,
            settle_steps=25,
            max_steps=5000,
            dt_fixed=1.0,
            print_every=60,
        )
        return float(err)

    def drop_at(self, x: float, y: float) -> None:
        # New episode for a clean visual
        self.sim.reset(num_agents=1)

        # Move above target
        self.move_to(x, y, self.safe_height)

        # Move to surface
        self.move_to(x, y, self.surface_height)

        # Hold at surface and trigger dispense
        # Many sims only register dispense when it is held for multiple frames
        for _ in range(25):
            self.sim.run([[0.0, 0.0, 0.0, 1]])

        # Then explicitly turn dispense off for a few frames
        for _ in range(5):
            self.sim.run([[0.0, 0.0, 0.0, 0]])

        # Retract
        self.move_to(x, y, self.safe_height)

