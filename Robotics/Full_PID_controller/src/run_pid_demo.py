import time
import csv
from pathlib import Path
from datetime import datetime

import numpy as np

from ot2_pid_controller import Simulation, OT2PID, run_to_target

try:
    import matplotlib.pyplot as plt
except Exception:
    plt = None


XMIN, XMAX = -0.1870, 0.2530
YMIN, YMAX = -0.1705, 0.2195
ZMIN, ZMAX = 0.1195, 0.2895
ZMIN_SAFE = 0.17
ZMAX_SAFE = ZMAX - 0.01


def save_pid_demo_report(
    targets,
    errors_m,
    out_dir: Path,
    error_trace_mm,
) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)

    csv_path = out_dir / "pid_demo_summary.csv"
    with open(csv_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["target_index", "target_x_m", "target_y_m", "target_z_m", "final_error_m", "final_error_mm"])
        for i, (tgt, err_m) in enumerate(zip(targets, errors_m)):
            err_mm = float(err_m) * 1000.0
            w.writerow([i, float(tgt[0]), float(tgt[1]), float(tgt[2]), float(err_m), float(err_mm)])

    if plt is None:
        print("matplotlib not available, saved csv only")
        return

    errs_mm = np.array(errors_m, dtype=float) * 1000.0
    x = np.arange(len(errs_mm), dtype=int)

    fig1 = plt.figure()
    ax1 = fig1.add_subplot(111)
    ax1.bar(x, errs_mm)
    ax1.set_xticks(x)
    ax1.set_xticklabels([str(i) for i in x])
    ax1.set_xlabel("Target index")
    ax1.set_ylabel("Final error mm")
    ax1.set_title("PID final error per target")
    fig1.tight_layout()
    fig1.savefig(str(out_dir / "pid_demo_errors.png"), dpi=200)
    plt.close(fig1)

    if error_trace_mm is None or len(error_trace_mm) == 0:
        return

    fig2 = plt.figure()
    ax2 = fig2.add_subplot(111)
    ax2.plot(error_trace_mm)
    ax2.set_xlabel("Logged step index (every 5 sim steps)")
    ax2.set_ylabel("Error mm")
    ax2.set_title("PID error over time across sequential targets")
    fig2.tight_layout()
    fig2.savefig(str(out_dir / "pid_demo_error_trace.png"), dpi=200)
    plt.close(fig2)


def main():
    sim = Simulation(num_agents=1)

    kp = (20.0, 20.0, 20.0)
    ki = (0.15, 0.15, 0.15)
    kd = (6.0, 6.0, 6.0)

    controller = OT2PID(kp, ki, kd, vel_limit=0.10, integral_limit=0.03)

    targets = [
        (XMIN, YMIN, ZMIN_SAFE),
        (XMAX, YMIN, ZMIN_SAFE),
        (XMIN, YMAX, ZMAX_SAFE),
        (XMAX, YMAX, ZMAX_SAFE),
    ]

    run_id = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = Path(__file__).resolve().parents[1] / "plots" / "pid_demo" / run_id

    errors_m = []
    error_trace_mm = []

    print("PID demo running. Start recording now.")
    time.sleep(1.0)

    for i, tgt in enumerate(targets):
        sim.reset(num_agents=1)
        print(f"demo_target_index={i} target={tgt}")

        err_m, _, trace_m = run_to_target(
            sim,
            controller,
            tgt,
            tol=0.0005,
            settle_steps=60,
            max_steps=15000,
            dt_fixed=1.0,
            print_every=8,
            log_every=5,
            return_trace=True,
        )

        errors_m.append(float(err_m))
        print(f"demo_target_index={i} final_error_m={err_m:.6f}")

        if len(error_trace_mm) > 0:
            error_trace_mm.append(float("nan"))
        error_trace_mm.extend([float(x) * 1000.0 for x in trace_m])

        time.sleep(0.6)

    save_pid_demo_report(targets=targets, errors_m=errors_m, out_dir=out_dir, error_trace_mm=error_trace_mm)
    print(f"Saved PID demo report to {out_dir}")

    print("PID demo finished.")


if __name__ == "__main__":
    main()
