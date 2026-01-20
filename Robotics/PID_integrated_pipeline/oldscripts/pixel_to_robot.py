# pixel_to_robot.py
import json
import numpy as np

def load_calibration(calib_json):
    with open(calib_json, "r") as f:
        data = json.load(f)

    px = np.array(data["pixel"], dtype=float)
    rb = np.array(data["robot"], dtype=float)

    return px, rb


def pixel_to_robot_xy(u, v, calib_json):
    px, rb = load_calibration(calib_json)

    # Solve affine transform: [u v 1] * A = [x y]
    A = []
    B = []

    for (ui, vi), (xi, yi) in zip(px, rb):
        A.append([ui, vi, 1, 0, 0, 0])
        A.append([0, 0, 0, ui, vi, 1])
        B.append(xi)
        B.append(yi)

    A = np.array(A)
    B = np.array(B)

    coeffs, *_ = np.linalg.lstsq(A, B, rcond=None)

    a, b, c, d, e, f = coeffs

    x = a * u + b * v + c
    y = d * u + e * v + f

    return float(x), float(y)
