# NumPy occupancy grid and ray updates from sensor distances.
import math

import numpy as np

from constants import (
    GRID_HEIGHT,
    GRID_RESOLUTION_M,
    GRID_WIDTH,
    OCCUPIED,
    FREE,
    UNKNOWN,
    WORLD_HEIGHT_M,
    WORLD_WIDTH_M,
)

Pose2D = tuple[float, float, float]
GridCell = tuple[int, int]
RAY_STEP_M = 0.01


class OccupancyGrid:
    """Robot belief map, initialized with only the known outer walls."""

    def __init__(self) -> None:
        self.grid: np.ndarray = np.full(
            (GRID_HEIGHT, GRID_WIDTH),
            UNKNOWN,
            dtype=np.uint8,
        )
        self.grid[0, :] = OCCUPIED
        self.grid[-1, :] = OCCUPIED
        self.grid[:, 0] = OCCUPIED
        self.grid[:, -1] = OCCUPIED

    @staticmethod
    def world_to_grid(x: float, y: float) -> GridCell:
        """Convert world coordinates to (row, column), with row 0 at the top."""
        col = math.floor(x / GRID_RESOLUTION_M)
        row = GRID_HEIGHT - 1 - math.floor(y / GRID_RESOLUTION_M)
        return row, col

    @staticmethod
    def grid_to_world(row: int, col: int) -> tuple[float, float]:
        """Return the world-space center of a grid cell."""
        x = (col + 0.5) * GRID_RESOLUTION_M
        y = (GRID_HEIGHT - row - 0.5) * GRID_RESOLUTION_M
        return x, y

    def mark_ray(
        self,
        pose: Pose2D,
        relative_angle: float,
        hit_distance: float,
        max_range: float,
    ) -> None:
        """Mark cells before a hit free and the hit cell occupied."""
        x, y, robot_angle = pose
        ray_angle = robot_angle + relative_angle
        has_hit = hit_distance < max_range
        end_distance = min(max(hit_distance, 0.0), max_range)
        steps = math.ceil(end_distance / RAY_STEP_M)

        for step in range(1, steps + 1):
            distance = min(step * RAY_STEP_M, end_distance)
            if has_hit and distance >= end_distance:
                break

            ray_x = x + math.cos(ray_angle) * distance
            ray_y = y + math.sin(ray_angle) * distance
            row, col = self.world_to_grid(ray_x, ray_y)

            if self._in_bounds(row, col) and self.grid[row, col] != OCCUPIED:
                self.grid[row, col] = FREE

        if has_hit:
            hit_x = x + math.cos(ray_angle) * end_distance
            hit_y = y + math.sin(ray_angle) * end_distance
            row, col = self._hit_cell(hit_x, hit_y)

            if self._in_bounds(row, col):
                self.grid[row, col] = OCCUPIED

    def _hit_cell(self, x: float, y: float) -> GridCell:
        """Map wall hits to the already-occupied outside grid ring."""
        row, col = self.world_to_grid(x, y)

        if x <= GRID_RESOLUTION_M:
            col = 0
        elif x >= WORLD_WIDTH_M - GRID_RESOLUTION_M:
            col = GRID_WIDTH - 1

        if y <= GRID_RESOLUTION_M:
            row = GRID_HEIGHT - 1
        elif y >= WORLD_HEIGHT_M - GRID_RESOLUTION_M:
            row = 0

        return row, col

    @staticmethod
    def _in_bounds(row: int, col: int) -> bool:
        return 0 <= row < GRID_HEIGHT and 0 <= col < GRID_WIDTH
