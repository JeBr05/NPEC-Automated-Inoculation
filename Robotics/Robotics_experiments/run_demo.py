import time
from sim_class import Simulation

def extract_xyz(state):
    if "robotId_1" in state:
        robot = state["robotId_1"]
    else:
        robot = state[next(iter(state.keys()))]
    p = robot["pipette_position"]
    return float(p[0]), float(p[1]), float(p[2])

def run_step(sim, vx, vy, vz):
    return sim.run([[vx, vy, vz, 0]])

def hold(sim, steps=4):
    for _ in range(steps):
        run_step(sim, 0.0, 0.0, 0.0)

def push_axes_to_limits(
    sim,
    label,
    dir_x,
    dir_y,
    dir_z,
    speed=0.60,
    eps_x=2e-6,
    eps_y=2e-6,
    eps_z=2e-6,
    stable_steps=10,
    min_steps=120,
    max_steps=30000,
):
    vx = dir_x * speed
    vy = dir_y * speed
    vz = dir_z * speed

    move_x = dir_x != 0
    move_y = dir_y != 0
    move_z = dir_z != 0

    state = run_step(sim, 0.0, 0.0, 0.0)
    prev = extract_xyz(state)

    stable_x = 0
    stable_y = 0
    stable_z = 0

    for step in range(max_steps):
        state = run_step(sim, vx, vy, vz)
        curr = extract_xyz(state)

        if move_x:
            if abs(curr[0] - prev[0]) < eps_x:
                stable_x += 1
            else:
                stable_x = 0
        else:
            stable_x = stable_steps

        if move_y:
            if abs(curr[1] - prev[1]) < eps_y:
                stable_y += 1
            else:
                stable_y = 0
        else:
            stable_y = stable_steps

        if move_z:
            if abs(curr[2] - prev[2]) < eps_z:
                stable_z += 1
            else:
                stable_z = 0
        else:
            stable_z = stable_steps

        done = False
        if step >= min_steps:
            done = (stable_x >= stable_steps) and (stable_y >= stable_steps) and (stable_z >= stable_steps)

        print(
            f"corner={label} step={step:05d} "
            f"cmd=({vx:+.2f},{vy:+.2f},{vz:+.2f}) "
            f"pos=({curr[0]:.4f},{curr[1]:.4f},{curr[2]:.4f}) "
            f"stable=({stable_x:02d},{stable_y:02d},{stable_z:02d})"
        )

        prev = curr

        if done:
            run_step(sim, 0.0, 0.0, 0.0)
            return curr

    run_step(sim, 0.0, 0.0, 0.0)
    return prev

def go_to_corner(sim, corner_label, xdir, ydir, zdir):
    if zdir != 0:
        pos_z = push_axes_to_limits(sim, corner_label + "_Z", 0, 0, zdir, min_steps=140)
        print(f"Reached {corner_label} Z stage pos=({pos_z[0]:.4f},{pos_z[1]:.4f},{pos_z[2]:.4f})")
        hold(sim)

    pos_xy = push_axes_to_limits(sim, corner_label + "_XY", xdir, ydir, 0, min_steps=140)
    print(f"Reached {corner_label} XY stage pos=({pos_xy[0]:.4f},{pos_xy[1]:.4f},{pos_xy[2]:.4f})")
    hold(sim)

def main():
    sim = Simulation(num_agents=1)
    sim.reset(num_agents=1)

    print("Corner sweep order 1, 4, 2, 3, 5, 8, 6, 7")
    hold(sim, steps=8)

    # Bottom face
    go_to_corner(sim, "1", -1, -1, -1)   # xmin ymin zmin
    go_to_corner(sim, "4", -1, +1, 0)    # xmin ymax zmin
    go_to_corner(sim, "2", +1, -1, 0)    # xmax ymin zmin
    go_to_corner(sim, "3", +1, +1, 0)    # xmax ymax zmin

    # Top face
    go_to_corner(sim, "5", -1, -1, +1)   # xmin ymin zmax
    go_to_corner(sim, "8", -1, +1, 0)    # xmin ymax zmax
    go_to_corner(sim, "6", +1, -1, 0)    # xmax ymin zmax
    go_to_corner(sim, "7", +1, +1, 0)    # xmax ymax zmax

    print("Done")

if __name__ == "__main__":
    main()
