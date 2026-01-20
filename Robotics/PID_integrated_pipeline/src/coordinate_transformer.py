from __future__ import annotations

from dataclasses import dataclass
from typing import List, Tuple

import numpy as np


@dataclass
class CoordinateTransformer:

    pix_pts: np.ndarray  # shape (4,2)
    robot_pts: np.ndarray  # shape (4,2)

    @staticmethod
    def from_peer_points() -> "CoordinateTransformer":
        # Your peer points
        pix = np.array([(4, 10), (2760, 12), (2760, 2748), (5, 2746)], dtype=np.float64)
        rob = np.array([(0.072, 0.0696), (0.072, 0.2195), (0.253, 0.2195), (0.253, 0.0646)], dtype=np.float64)
        return CoordinateTransformer(pix_pts=pix, robot_pts=rob)

    def pixel_to_robot_xy(self, u: float, v: float) -> Tuple[float, float]:
        p0, p1, p2, p3 = self.pix_pts
        r0, r1, r2, r3 = self.robot_pts

        # Normalized coordinates inside the plate rectangle, using corner pixel spans
        # u spans left to right between p0 and p1
        # v spans top to bottom between p0 and p3
        u0, v0 = p0
        u1, _ = p1
        _, v3 = p3

        denom_u = (u1 - u0)
        denom_v = (v3 - v0)

        if abs(denom_u) < 1e-9 or abs(denom_v) < 1e-9:
            raise ValueError("Bad calibration: pixel corner spans are zero")

        nx = (u - u0) / denom_u
        ny = (v - v0) / denom_v

        # Clamp to [0,1] so we never target outside the robot plate bounds
        nx = float(np.clip(nx, 0.0, 1.0))
        ny = float(np.clip(ny, 0.0, 1.0))

        # Axis swap mapping derived from your points:
        # pixel x drives robot y
        # pixel y drives robot x
        x_top = r0[0]
        x_bottom = r3[0]
        y_left = r0[1]
        y_right = r1[1]

        rx = x_top + ny * (x_bottom - x_top)
        ry = y_left + nx * (y_right - y_left)

        return float(rx), float(ry)

    def plate_bbox_px(self) -> Tuple[int, int, int, int]:
        xs = self.pix_pts[:, 0]
        ys = self.pix_pts[:, 1]
        x0 = int(np.floor(xs.min()))
        x1 = int(np.ceil(xs.max()))
        y0 = int(np.floor(ys.min()))
        y1 = int(np.ceil(ys.max()))
        return x0, y0, x1, y1
    
    def pixel_list_to_robot(self, tips_px):
        """
        Convert a list of pixel points [(u,v), ...] into robot XY points [(x,y), ...].
        """
        out = []
        for (u, v) in tips_px:
            x, y = self.pixel_to_robot(u, v)
            out.append((x, y))
        return out

