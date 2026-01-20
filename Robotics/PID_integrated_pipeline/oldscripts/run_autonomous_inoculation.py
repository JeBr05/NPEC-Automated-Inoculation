import os
from pathlib import Path

import cv2

from .cv_tip_detector import RootTipDetector, save_debug_overlay
from ..src.coordinate_transform import load_calibration, build_homography, apply_homography
from .plate_roi import detect_plate_corners_px
from .pid_integration import PIDInoculator


XMIN, XMAX = -0.1870, 0.2530
YMIN, YMAX = -0.1705, 0.2195

X_OFFSET = 0.0
Y_OFFSET = 0.0


def _pick_plate_image() -> str:
    env = os.environ.get("OT2_PLATE_IMAGE", "").strip()
    if env and os.path.isfile(env):
        return env

    root = Path(__file__).resolve().parents[1]
    plates = root / "assets" / "plates"
    pngs = sorted(list(plates.glob("*.png")))
    if not pngs:
        raise FileNotFoundError(f"No png images found in {plates}")
    return str(pngs[0])


def main():
    plate_image = _pick_plate_image()

    # Debug: confirm image size
    img = cv2.imread(plate_image, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(f"Could not read image: {plate_image}")
    h, w = img.shape[:2]
    print("plate_size_px", w, h)

    # Run detector
    tips_px = get_root_tips_pixels_from_task8(plate_image)
    print("first_5_tips_px", tips_px[:5])

    # Debug: ensure every tip is inside the image
    for i, (u, v) in enumerate(tips_px):
        if not (0 <= u < w and 0 <= v < h):
            raise ValueError(
                f"Tip pixel out of bounds: i={i} (u,v)=({u},{v}) but image is (w,h)=({w},{h})"
            )

    # then continue with pixel->robot conversion and inoculation...




def main() -> None:
    proj_root = Path(__file__).resolve().parents[1]
    plate_image = _pick_plate_image()
    calib_json = str(proj_root / "assets" / "calibration" / "calib_points.json")

    print(f"plate_image={plate_image}")
    print(f"calib_json={calib_json}")

    # Load robot corners from your json
    _, robot_corners = load_calibration(calib_json)

    # Detect the real plate region corners in the plate image
    plate_corners_px = detect_plate_corners_px(plate_image)
    print(f"detected_plate_corners_px={plate_corners_px}")

    H = build_homography(plate_corners_px, robot_corners)

    detector = RootTipDetector(max_roots=6, min_area=150)
    tips_px = detector.detect_from_path(plate_image)

    img = cv2.imread(plate_image, cv2.IMREAD_COLOR)
    debug_out = proj_root / "assets" / "debug" / "tips_overlay.png"
    save_debug_overlay(img, tips_px, str(debug_out))
    print(f"debug_overlay={debug_out}")

    if not tips_px:
        print("No root tips found. Open the overlay and confirm the red circles.")
        return

    robot_pts = []
    for (px, py) in tips_px:
        rx, ry = apply_homography(H, px, py)
        robot_pts.append((rx, ry))
   
    rx = rx + X_OFFSET
    ry = ry + Y_OFFSET
    rx = max(XMIN, min(XMAX, rx))
    ry = max(YMIN, min(YMAX, ry))

    robot_pts.append((rx, ry))

    # Heights
    surface_height = 0.1695
    safe_height = surface_height + 0.010

    inoc = PIDInoculator(safe_height=safe_height, surface_height=surface_height)

    for i, (rx, ry) in enumerate(robot_pts):
        print(f"TIP {i} px={tips_px[i]} robot=({rx:.4f},{ry:.4f})")
        inoc.drop_at(rx, ry)


if __name__ == "__main__":
    main()
