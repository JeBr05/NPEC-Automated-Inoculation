import os
from pathlib import Path

import cv2
import numpy as np

from .cv_tip_detector import detect_root_tips_simple, crop_petri_to_gray, save_debug_overlay


def fallback_points(image_path, n=5):
    bgr = cv2.imread(image_path, cv2.IMREAD_COLOR)
    if bgr is None:
        return []

    _, roi_gray, bbox = crop_petri_to_gray(bgr)
    y0, y1, x0, x1 = bbox

    h, w = roi_gray.shape[:2]
    xs = np.linspace(int(w * 0.25), int(w * 0.75), n).astype(int)
    y = int(h * 0.70)

    pts = []
    for x in xs:
        pts.append((int(x0 + x), int(y0 + y)))
    return pts


def get_root_tips_pixels(image_path, max_tips=5):
    if not os.path.isfile(image_path):
        raise FileNotFoundError("Plate image not found: " + image_path)

    tips = detect_root_tips_simple(image_path, max_tips=max_tips)

    if not tips:
        print("No tips detected by simple CV. Using fallback targets.")
        tips = fallback_points(image_path, n=max_tips)

    debug_dir = Path(__file__).resolve().parents[1] / "assets" / "debug"
    debug_dir.mkdir(parents=True, exist_ok=True)
    dbg_path = str(debug_dir / "detected_tips.png")
    save_debug_overlay(image_path, tips, dbg_path)
    print("debug_overlay", dbg_path)

    return tips
