from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Tuple, Optional

import os
import cv2
import numpy as np


@dataclass
class RootTipDetector:
    n_plants: int = 5
    default_image: Optional[str] = field(default=None)

    def __post_init__(self):
        if self.default_image is not None:
            if not os.path.isfile(self.default_image):
                raise FileNotFoundError(f"Plate image path invalid: {self.default_image}")

    def detect_root_tips_px(self, image_path: Optional[str] = None) -> List[Tuple[int, int]]:
        # Use passed image_path if given, else fallback to default_image
        if image_path is None:
            if self.default_image is None:
                raise ValueError("No image_path provided and no default_image set on RootTipDetector.")
            image_path = self.default_image

        img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
        if img is None:
            raise FileNotFoundError(f"Could not read image: {image_path}")

        h, w = img.shape[:2]

        x0, y0, x1, y1 = 100, 100, 2700, 2700
        x0 = max(0, min(w - 1, x0))
        x1 = max(0, min(w, x1))
        y0 = max(0, min(h - 1, y0))
        y1 = max(0, min(h, y1))

        roi = img[y0:y1, x0:x1].copy()
        rh, rw = roi.shape[:2]

        blur = cv2.GaussianBlur(roi, (5, 5), 0)

        bin0 = cv2.adaptiveThreshold(
            blur,
            255,
            cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
            cv2.THRESH_BINARY_INV,
            51,
            7,
        )

        top_cut = int(0.20 * rh)
        bin0[:top_cut, :] = 0

        kernel = np.ones((3, 3), np.uint8)
        bin1 = cv2.morphologyEx(bin0, cv2.MORPH_OPEN, kernel, iterations=1)
        bin1 = cv2.morphologyEx(bin1, cv2.MORPH_CLOSE, kernel, iterations=2)

        H, W = bin1.shape[:2]
        top_margin = int(0.02 * H)
        bottom_cut = int(0.08 * H)
        side_margin = int(0.02 * W)

        bin1[:top_margin, :] = 0
        bin1[H - bottom_cut :, :] = 0
        bin1[:, :side_margin] = 0
        bin1[:, W - side_margin :] = 0

        tips: List[Tuple[int, int]] = []
        strip_w = max(1, rw // self.n_plants)

        seed_band = int(0.40 * rh)
        min_height = int(0.10 * rh)
        min_area = 150

        for i in range(self.n_plants):
            sx0 = i * strip_w
            sx1 = (i + 1) * strip_w if i < self.n_plants - 1 else rw

            if i > 0:
                sx0 = max(0, sx0 - 10)
            if i < self.n_plants - 1:
                sx1 = min(rw, sx1 + 10)

            strip = bin1[:, sx0:sx1]

            n, labels, stats, _ = cv2.connectedComponentsWithStats(strip, connectivity=8)

            best_label = None
            best_score = -1.0

            for lab in range(1, n):
                x, y, w_box, h_box, area = stats[lab]
                if area < min_area:
                    continue

                y_top = y
                y_bottom = y + h_box
                height = h_box

                if y_top > seed_band:
                    continue

                score = float(y_bottom) + 0.1 * float(height) + 0.001 * float(area)
                if score > best_score:
                    best_score = score
                    best_label = lab

            if best_label is not None:
                ys, xs = np.where(labels == best_label)
                if len(xs) > 0:
                    y_tip = int(ys.max())
                    band = 30
                    sel = ys >= max(0, y_tip - band)
                    xs_band = xs[sel]
                    x_tip = int(np.median(xs_band)) if len(xs_band) else int(np.median(xs))

                    if i > 0:
                        x_tip = max(10, x_tip)
                    if i < self.n_plants - 1:
                        x_tip = min(strip.shape[1] - 10, x_tip)

                    u = x0 + sx0 + x_tip
                    v = y0 + y_tip
                    tips.append((int(u), int(v)))
                    continue

            ys, xs = np.where(strip > 0)
            if len(xs) >= 20:
                y_tip = int(ys.max())
                band = 30
                sel = ys >= max(0, y_tip - band)
                xs_band = xs[sel]

                if len(xs_band) > 0:
                    x_tip = int(np.median(xs_band))
                    x_tip = max(10, min(strip.shape[1] - 10, x_tip))
                else:
                    x_tip = strip.shape[1] // 2

                u = x0 + sx0 + x_tip
                v = y0 + y_tip
                tips.append((int(u), int(v)))

        tips = sorted(tips, key=lambda p: p[0])

        while len(tips) < self.n_plants:
            missing_idx = len(tips)
            expected_x = x0 + (missing_idx * strip_w) + strip_w // 2
            expected_y = y0 + rh // 2
            tips.append((int(expected_x), int(expected_y)))
            tips = sorted(tips, key=lambda p: p[0])

        return tips[: self.n_plants]


def save_debug_overlay(image_or_bgr, tips_px, out_path):
    if isinstance(image_or_bgr, str):
        img = cv2.imread(image_or_bgr, cv2.IMREAD_COLOR)
        if img is None:
            raise FileNotFoundError(f"Could not read image for overlay: {image_or_bgr}")
    else:
        img = image_or_bgr.copy()

    for i, (u, v) in enumerate(tips_px):
        u = max(20, min(img.shape[1] - 20, int(u)))
        v = max(20, min(img.shape[0] - 20, int(v)))
        cv2.circle(img, (u, v), 18, (0, 0, 255), 3)
        cv2.putText(img, str(i + 1), (u - 10, v - 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

    outp = Path(out_path)
    outp.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(outp), img)
