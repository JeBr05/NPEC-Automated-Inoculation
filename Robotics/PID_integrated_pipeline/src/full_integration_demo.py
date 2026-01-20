from __future__ import annotations

import os
from pathlib import Path
from typing import List, Tuple

import cv2

from .cv_detection import RootTipDetector, save_debug_overlay

from .coordinate_transformer import CoordinateTransformer
from .pid_control import PIDMover


def pick_plate_image() -> str:
    return r"C:\Users\19102\OneDrive\Documents\GitHub\2025-26b-fai2-adsai-JeroenBrouwer240915\task12_13_integration_benchmarking\assets\plates\033_43-14-ROOT1-2023-08-08_control_pH7_-Fe+B_col0_03-Fish Eye Corrected.png"



def main():
    root = Path(__file__).resolve().parents[1]
    calib_json = root / "assets" / "calibration" / "sample_tips.json"

    plate_image = pick_plate_image()
    print(f"plate_image={plate_image}")
    print(f"calib_json={calib_json}")

    detector = RootTipDetector(n_plants=5)
    tips_px = detector.detect_root_tips_px(plate_image)

    if not tips_px:
        raise RuntimeError("No root tips detected. Check your image, or use the working cv_tip_detector in the repo.")

    # Sort right->left (higher u to lower u)
    detector = RootTipDetector(n_plants=5)
    detector = RootTipDetector(n_plants=5)
    tips_px = detector.detect_root_tips_px(plate_image)


    print("tips_px (right->left):", tips_px)

    # Debug overlay
    img_bgr = cv2.imread(plate_image, cv2.IMREAD_COLOR)
    debug_path = root / "assets" / "debug" / "tips_overlay.png"
    save_debug_overlay(img_bgr, tips_px, str(debug_path))
    print(f"wrote {debug_path}")

    tfm = CoordinateTransformer.from_peer_points()
    tips_xy = [tfm.pixel_to_robot_xy(u, v) for (u, v) in tips_px]
    print("tips_robot_xy:", tips_xy)

    # Heights: use Task09 typical values. Adjust if needed.
    Z_SURFACE = 0.1695   # plate surface where drop should happen (tune if your sim uses different)
    Z_SAFE = 0.1795      # safe travel height above surface

    mover = PIDMover(print_every=60)
    mover.reset()

    for i, (x, y) in enumerate(tips_xy):
        print(f"\nTARGET {i}: x={x:.4f} y={y:.4f}")
        print(" move safe...")
        mover.move_to_xyz(x, y, Z_SAFE)
        print(" descend...")
        mover.move_to_xyz(x, y, Z_SURFACE)
        print(" drop once...")
        mover.drop_once()
        print(" lift...")
        mover.move_to_xyz(x, y, Z_SAFE)

    print("\nDone.")


if __name__ == "__main__":
    main()
