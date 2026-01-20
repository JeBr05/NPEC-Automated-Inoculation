from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import List, Tuple

import cv2
import numpy as np

import csv
from datetime import datetime
from typing import Any, Dict, Optional

try:
    import matplotlib.pyplot as plt
except Exception:
    plt = None

def write_pid_report(
    records: list[dict[str, Any]],
    out_dir: str,
    success_threshold_mm: float,
    per_step_errors: Optional[list[list[float]]] = None,
) -> None:
    out_path = Path(out_dir)
    out_path.mkdir(parents=True, exist_ok=True)

    csv_path = out_path / "pid_eval_summary.csv"
    fieldnames = [
        "run_id",
        "target_id",
        "target_x_m",
        "target_y_m",
        "target_z_m",
        "final_x_m",
        "final_y_m",
        "final_z_m",
        "final_error_mm",
        "success_threshold_mm",
        "success",
    ]

    with open(csv_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        for r in records:
            w.writerow(r)

    errs = np.array([float(r["final_error_mm"]) for r in records], dtype=float)
    success_rate = float(np.mean(errs <= float(success_threshold_mm))) if len(errs) else 0.0

    print("PID evaluation summary")
    print(f"Runs: {len(records)}")
    print(f"Threshold mm: {success_threshold_mm}")
    print(f"Success rate: {success_rate:.3f}")
    if len(errs):
        print(f"Mean mm: {float(np.mean(errs)):.3f}")
        print(f"Median mm: {float(np.median(errs)):.3f}")
        print(f"Max mm: {float(np.max(errs)):.3f}")

    for r in records:
        tid = r["target_id"]
        e = float(r["final_error_mm"])
        s = r["success"]
        print(f"{tid}\t{e:.3f}\t{s}")

    if plt is None:
        print("matplotlib not available, skipping plots")
        return

    labels = [str(r["target_id"]) for r in records]
    x = np.arange(len(labels), dtype=int)

    fig1 = plt.figure()
    ax1 = fig1.add_subplot(111)
    ax1.bar(x, errs)
    ax1.set_xticks(x)
    ax1.set_xticklabels(labels, rotation=45, ha="right")
    ax1.set_ylabel("Final error mm")
    ax1.set_title("PID final error per target")
    fig1.tight_layout()
    fig1.savefig(str(out_path / "pid_eval_errors.png"), dpi=200)
    plt.close(fig1)

    if per_step_errors is None or len(per_step_errors) == 0:
        return

    max_len = max(len(s) for s in per_step_errors)
    mat = np.full((len(per_step_errors), max_len), np.nan, dtype=float)
    for i, seq in enumerate(per_step_errors):
        if len(seq):
            mat[i, : len(seq)] = np.array(seq, dtype=float)

    mean_seq = np.nanmean(mat, axis=0)

    fig2 = plt.figure()
    ax2 = fig2.add_subplot(111)
    ax2.plot(mean_seq)
    ax2.set_xlabel("Step")
    ax2.set_ylabel("Mean error mm")
    ax2.set_title("PID mean error over time")
    fig2.tight_layout()
    fig2.savefig(str(out_path / "pid_eval_error_over_time.png"), dpi=200)
    plt.close(fig2)


@dataclass
class RootTipDetector:
    n_plants: int = 5

    def detect_root_tips_px(self, image_path: str) -> List[Tuple[int, int]]:
        img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
        if img is None:
            raise FileNotFoundError(f"Could not read image: {image_path}")

        h, w = img.shape[:2]

        # Use nearly the full plate area, just avoiding the very edges
        x0, y0, x1, y1 = 50, 50, w - 50, h - 50
        x0 = max(0, min(w - 1, x0))
        x1 = max(0, min(w, x1))
        y0 = max(0, min(h - 1, y0))
        y1 = max(0, min(h, y1))

        roi = img[y0:y1, x0:x1].copy()
        rh, rw = roi.shape[:2]

        # Preprocess: blur then emphasize dark thin structures
        blur = cv2.GaussianBlur(roi, (5, 5), 0)

        # Roots are darker than background. Use adaptive threshold.
        # Invert so roots become white in binary mask.
        bin0 = cv2.adaptiveThreshold(
            blur,
            255,
            cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
            cv2.THRESH_BINARY_INV,
            51,
            7,
        )

        # Remove top condensation region where lots of texture exists
        top_cut = int(0.18 * rh)
        bin0[:top_cut, :] = 0

        # Remove tiny speckles and connect root segments a bit
        kernel = np.ones((3, 3), np.uint8)
        bin1 = cv2.morphologyEx(bin0, cv2.MORPH_OPEN, kernel, iterations=1)
        bin1 = cv2.morphologyEx(bin1, cv2.MORPH_CLOSE, kernel, iterations=2)

        # Very minimal border masking to keep as much valid area as possible
        H, W = bin1.shape[:2]
        top_margin = int(0.01 * H)
        bottom_cut = int(0.05 * H)  
        side_margin = int(0.01 * W)

        bin1[:top_margin, :] = 0
        bin1[H - bottom_cut :, :] = 0
        bin1[:, :side_margin] = 0
        bin1[:, W - side_margin :] = 0

        # First pass: Find all significant root components in the image
        n_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(bin1, connectivity=8)
        
        # Collect all valid root components
        root_components = []
        min_area = 100
        seed_band = int(0.45 * rh)
        min_height = int(0.08 * rh)
        
        for lab in range(1, n_labels):
            x, y, w_box, h_box, area = stats[lab]
            
            if area < min_area:
                continue
            if y > seed_band:  # Must start in upper portion
                continue
            if h_box < min_height:
                continue
                
            # Get the bottommost point of this component
            ys, xs = np.where(labels == lab)
            if len(ys) > 0:
                y_bottom = int(ys.max())
                # Get X coordinate at the bottom
                band = 30
                sel = ys >= max(0, y_bottom - band)
                xs_band = xs[sel]
                x_center = int(np.median(xs_band)) if len(xs_band) else int(np.median(xs))
                
                root_components.append({
                    'x': x0 + x_center,
                    'y': y0 + y_bottom,
                    'x_top': x0 + int(centroids[lab][0]),
                    'area': area,
                    'height': h_box,
                    'label': lab
                })
        
        # Sort components by X coordinate (left to right)
        root_components.sort(key=lambda r: r['x'])
        
        # If we have more than n_plants components, we need to merge or select
        if len(root_components) > self.n_plants:
            # Group nearby components and select the best one from each group
            merged = []
            used = set()
            
            for i, comp in enumerate(root_components):
                if i in used:
                    continue
                    
                # Group with nearby components (within 100 pixels)
                group = [comp]
                used.add(i)
                
                for j in range(i + 1, len(root_components)):
                    if j in used:
                        continue
                    if abs(root_components[j]['x'] - comp['x']) < 100:
                        group.append(root_components[j])
                        used.add(j)
                
                # Select the best from the group (furthest down)
                best = max(group, key=lambda c: c['y'])
                merged.append(best)
            
            root_components = merged
        
        # Convert to final tip list
        tips = [(comp['x'], comp['y']) for comp in root_components]
        
        # If we have fewer than n_plants, try to find missing ones
        if len(tips) < self.n_plants:
            # Divide the image into equal strips and check which are missing
            strip_w = rw // self.n_plants
            existing_strips = set()
            
            for x, y in tips:
                strip_idx = min(self.n_plants - 1, max(0, (x - x0) // strip_w))
                existing_strips.add(strip_idx)
            
            # For missing strips, do a more aggressive search
            for strip_idx in range(self.n_plants):
                if strip_idx in existing_strips:
                    continue
                    
                sx0 = strip_idx * strip_w
                sx1 = (strip_idx + 1) * strip_w if strip_idx < self.n_plants - 1 else rw
                strip = bin1[:, sx0:sx1]
                
                # Look for any pixels in this strip
                ys, xs = np.where(strip > 0)
                if len(ys) > 10:  # Very low threshold
                    y_tip = int(ys.max())
                    band = 20
                    sel = ys >= max(0, y_tip - band)
                    xs_band = xs[sel]
                    x_tip = int(np.median(xs_band)) if len(xs_band) else strip.shape[1] // 2
                    
                    tips.append((x0 + sx0 + x_tip, y0 + y_tip))
        
        # Final sort from left to right
        tips = sorted(tips, key=lambda p: p[0])
        
        # Ensure we return exactly n_plants
        return tips[:self.n_plants]


def save_debug_overlay(img_bgr, tips_px, out_path):
    img = img_bgr.copy()
    
    # Draw circles for each detected tip
    for i, (u, v) in enumerate(tips_px):
        cv2.circle(img, (int(u), int(v)), 18, (0, 0, 255), 3)
        # Add plant number
        cv2.putText(img, str(i+1), (int(u)-10, int(v)-25), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    
    outp = Path(out_path)
    outp.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(outp), img)