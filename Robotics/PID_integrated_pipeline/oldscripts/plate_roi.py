from typing import List, Tuple
import cv2
import numpy as np


def _order_corners(pts: np.ndarray) -> np.ndarray:
    # pts shape (4,2)
    s = pts.sum(axis=1)
    diff = np.diff(pts, axis=1).reshape(-1)

    tl = pts[np.argmin(s)]
    br = pts[np.argmax(s)]
    tr = pts[np.argmin(diff)]
    bl = pts[np.argmax(diff)]
    return np.array([tl, tr, br, bl], dtype=np.float32)


def detect_plate_corners_px(image_path: str) -> List[Tuple[int, int]]:
    """
    Detects the inner plate area corners in the plate image.
    Returns 4 corners ordered: top left, top right, bottom right, bottom left.
    """
    img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(f"Could not read image: {image_path}")

    h, w = img.shape[:2]

    g = cv2.GaussianBlur(img, (7, 7), 0)

    # Edges then largest contour
    edges = cv2.Canny(g, 30, 120)

    edges = cv2.dilate(edges, None, iterations=2)
    edges = cv2.erode(edges, None, iterations=1)

    cnts, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        raise RuntimeError("Could not find plate contour. Try another plate image.")

    cnt = max(cnts, key=cv2.contourArea)

    peri = cv2.arcLength(cnt, True)
    approx = cv2.approxPolyDP(cnt, 0.02 * peri, True)

    if len(approx) < 4:
        raise RuntimeError("Plate contour approximation failed. Try another plate image.")

    # If more than 4 points, use minimum area rectangle
    if len(approx) != 4:
        rect = cv2.minAreaRect(cnt)
        box = cv2.boxPoints(rect)
        pts = box.astype(np.float32)
    else:
        pts = approx.reshape(-1, 2).astype(np.float32)

    pts = _order_corners(pts)

    corners = [(int(pts[i, 0]), int(pts[i, 1])) for i in range(4)]

    # Sanity check: corners should be inside image
    for x, y in corners:
        if x < 0 or y < 0 or x >= w or y >= h:
            raise RuntimeError("Detected corners are out of bounds. Detection is unstable on this image.")

    return corners
