import os
import sys
import json

from PIL import Image

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
TASK12_DIR = os.path.join(REPO_ROOT, "task12_13_integration_benchmarking")
CALIB_PATH = os.path.join(TASK12_DIR, "assets", "calibration", "calib_points.json")

def load_plate_image_path():
    env = os.environ.get("OT2_PLATE_IMAGE", "").strip()
    if env and os.path.isfile(env):
        return env

    # fallback: if you have a sample_plate.png
    fallback = os.path.join(TASK12_DIR, "assets", "plates", "sample_plate.png")
    if os.path.isfile(fallback):
        return fallback

    raise FileNotFoundError(
        "No plate image found.\n"
        "Set OT2_PLATE_IMAGE to a valid file path, or place sample_plate.png in assets/plates."
    )

def get_image_size_px(path):
    img = Image.open(path)
    w, h = img.size
    return int(w), int(h)

def main():
    plate_path = load_plate_image_path()
    w, h = get_image_size_px(plate_path)

    print("Plate image:", plate_path)
    print("Image size px:", (w, h))
    print()
    print("Paste your two saved robot corners (right side):")
    print("Top right then bottom right.")
    print("Example: 0.1252 0.2123")
    print()

    tr = input("Top right robot (x y): ").strip().split()
    br = input("Bottom right robot (x y): ").strip().split()

    if len(tr) != 2 or len(br) != 2:
        raise ValueError("You must enter exactly two numbers for each corner")

    x_tr, y_tr = float(tr[0]), float(tr[1])
    x_br, y_br = float(br[0]), float(br[1])

    if abs(x_tr - x_br) > 0.01:
        print("Warning: your two right corners do not have similar X. Continuing anyway.")

    height_robot = y_tr - y_br
    if height_robot <= 0:
        raise ValueError("Top right Y must be greater than bottom right Y")

    # Square assumption: width equals height
    width_robot = height_robot
    x_left = x_tr - width_robot

    tl = (x_left, y_tr)
    trp = (x_tr, y_tr)
    brp = (x_br, y_br)
    bl = (x_left, y_br)

    print()
    print("Computed corners (robot xy):")
    print("Top left   ", tl)
    print("Top right  ", trp)
    print("Bottom right", brp)
    print("Bottom left ", bl)
    print()
    print("Robot width used:", width_robot, "m")
    print("Robot height used:", height_robot, "m")
    print()

    # Pixel corners in standard image coordinates:
    # (0,0) top left, (w,0) top right, (w,h) bottom right, (0,h) bottom left
    calib = {
        "pixel": [
            [0, 0],
            [w, 0],
            [w, h],
            [0, h],
        ],
        "robot": [
            [tl[0], tl[1]],
            [trp[0], trp[1]],
            [brp[0], brp[1]],
            [bl[0], bl[1]],
        ],
        "meta": {
            "plate_image": plate_path,
            "assumption": "square plate: robot_width equals robot_height",
        },
    }

    os.makedirs(os.path.dirname(CALIB_PATH), exist_ok=True)
    with open(CALIB_PATH, "w", encoding="utf-8") as f:
        json.dump(calib, f, indent=2)

    print("Wrote calibration to:", CALIB_PATH)
    print("Next: rerun run_autonomous_inoculation.py")

if __name__ == "__main__":
    main()
