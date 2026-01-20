import os
import sys
import random

# Make sure imports resolve from this src folder
THIS_DIR = os.path.dirname(__file__)
if THIS_DIR not in sys.path:
    sys.path.insert(0, THIS_DIR)

# Import everything through the wrapper that sets the correct working directory
from ot2_pid_controller import Simulation, OT2PID, run_to_target

XMIN, XMAX = -0.1870, 0.2530
YMIN, YMAX = -0.1705, 0.2195
ZMIN, ZMAX =  0.1195, 0.2895

def random_target():
    return (
        random.uniform(XMIN, XMAX),
        random.uniform(YMIN, YMAX),
        random.uniform(ZMIN, ZMAX),
    )

def main():
    print("tune_pid.py CWD at start:", os.getcwd())

    sim = Simulation(num_agents=1)

    kp = (20.0, 20.0, 20.0)
    ki = (0.15, 0.15, 0.15)
    kd = (6.0, 6.0, 6.0)

    controller = OT2PID(kp, ki, kd, vel_limit=0.10, integral_limit=0.03)

    targets = [
        (XMIN, YMIN, ZMIN),
        (XMAX, YMIN, ZMIN),
        (XMIN, YMAX, ZMAX),
        (XMAX, YMAX, ZMAX),
        random_target(),
        random_target(),
    ]

    errors = []
    for i, tgt in enumerate(targets):
        sim.reset(num_agents=1)
        print("target_index", i, "target", tgt)
        final_err, _ = run_to_target(
            sim,
            controller,
            tgt,
            tol=0.0005,
            settle_steps=60,
            max_steps=15000,
            dt_fixed=1.0,
            print_every=15,
        )
        errors.append(final_err)
        print("final_error_m", f"{final_err:.6f}")

    mean_err = sum(errors) / len(errors)
    worst_err = max(errors)

    print("mean_error_m", f"{mean_err:.6f}")
    print("worst_error_m", f"{worst_err:.6f}")
    print("kp", kp, "ki", ki, "kd", kd)

if __name__ == "__main__":
    main()
