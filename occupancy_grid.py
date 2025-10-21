from __future__ import annotations

import math
from typing import Iterable, Tuple

import numpy as np


class OccupancyGridMap:
    def __init__(
        self,
        width_m: float = 12.0,
        height_m: float = 12.0,
        resolution_m: float = 0.01,
        logodds_occ: float = 2.0,
        logodds_free: float = -1.5,
        logodds_min: float = -5.0,
        logodds_max: float = 5.0,
    ) -> None:
        self.width_m = float(width_m)
        self.height_m = float(height_m)
        self.resolution_m = float(resolution_m)

        self.width_cells = int(math.ceil(self.width_m / self.resolution_m))
        self.height_cells = int(math.ceil(self.height_m / self.resolution_m))

        self.logodds = np.zeros((self.height_cells, self.width_cells), dtype=np.float32)

        self.logodds_occ = float(logodds_occ)
        self.logodds_free = float(logodds_free)
        self.logodds_min = float(logodds_min)
        self.logodds_max = float(logodds_max)

        # World origin (0,0) at map center, x right, y up.
        self.origin_x_m = self.width_m / 2.0
        self.origin_y_m = self.height_m / 2.0

    # --- Coordinate conversions ---
    def world_to_map(self, x_m: float, y_m: float) -> Tuple[int, int]:
        col = int(round((x_m + self.origin_x_m) / self.resolution_m))
        row = int(round((self.origin_y_m - y_m) / self.resolution_m))
        return row, col

    def map_to_world(self, row: int, col: int) -> Tuple[float, float]:
        x = (col * self.resolution_m) - self.origin_x_m
        y = self.origin_y_m - (row * self.resolution_m)
        return x, y

    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.height_cells and 0 <= col < self.width_cells

    # --- Ray tracing and updates ---
    @staticmethod
    def _bresenham_line(r0: int, c0: int, r1: int, c1: int):
        dr = abs(r1 - r0)
        dc = abs(c1 - c0)
        sr = 1 if r1 >= r0 else -1
        sc = 1 if c1 >= c0 else -1
        r, c = r0, c0
        if dc > dr:
            err = dc // 2
            while c != c1:
                yield r, c
                err -= dr
                if err < 0:
                    r += sr
                    err += dc
                c += sc
            yield r, c
        else:
            err = dr // 2
            while r != r1:
                yield r, c
                err -= dc
                if err < 0:
                    c += sc
                    err += dr
                r += sr
            yield r, c

    def _update_cell(self, row: int, col: int, delta: float) -> None:
        if not self.in_bounds(row, col):
            return
        v = float(self.logodds[row, col]) + float(delta)
        if v < self.logodds_min:
            v = self.logodds_min
        elif v > self.logodds_max:
            v = self.logodds_max
        self.logodds[row, col] = v

    def update_with_scan(
        self,
        robot_x_m: float,
        robot_y_m: float,
        robot_theta_rad: float,
        scan_points: Iterable[Tuple[float, float]],
        mark_endpoints_as_occ: bool = True,
        free_decay_along_ray: bool = False,
    ) -> None:
        """
        Update the occupancy grid using a single scan.

        scan_points: iterable of (angle_deg, distance_m) pairs in the robot frame.
        """
        robot_row, robot_col = self.world_to_map(robot_x_m, robot_y_m)

        for angle_deg, distance_m in scan_points:
            if not (distance_m > 0.0 and np.isfinite(distance_m)):
                continue

            # Global ray angle
            angle_rad = math.radians(angle_deg) + robot_theta_rad
            end_x = robot_x_m + distance_m * math.cos(angle_rad)
            end_y = robot_y_m + distance_m * math.sin(angle_rad)

            end_row, end_col = self.world_to_map(end_x, end_y)

            # Ray trace from robot to endpoint
            ray_cells = list(self._bresenham_line(robot_row, robot_col, end_row, end_col))
            if len(ray_cells) == 0:
                continue

            # Free cells: all but the last cell
            if len(ray_cells) >= 2:
                for (r, c) in ray_cells[:-1]:
                    self._update_cell(r, c, self.logodds_free if not free_decay_along_ray else self.logodds_free / len(ray_cells))

            # Occupied cell: endpoint
            if mark_endpoints_as_occ:
                r_end, c_end = ray_cells[-1]
                self._update_cell(r_end, c_end, self.logodds_occ)

    def probabilities(self) -> np.ndarray:
        # Convert log-odds to probability in [0,1]
        return 1.0 - 1.0 / (1.0 + np.exp(self.logodds))
