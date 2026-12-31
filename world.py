# True world and sensor-ray intersections.
import math
import random
from typing import Final

from constants import (
    DEFAULT_SEED,
    GOAL_POSITION_M,
    GRID_HEIGHT,
    GRID_RESOLUTION_M,
    GRID_WIDTH,
    OBSTACLE_CLEARANCE_M,
    OBSTACLE_COUNT,
    OBSTACLE_MAX_SIZE_CELLS,
    OBSTACLE_MIN_SIZE_CELLS,
    START_POSITION_M,
    WORLD_HEIGHT_M,
    WORLD_WIDTH_M,
)

Pose2D = tuple[float, float, float]
Obstacle = tuple[float, float, float, float]
RAY_STEP_M: Final[float] = 0.01
MAX_PLACEMENT_ATTEMPTS: Final[int] = 500


def generate_obstacles(seed: int, count: int) -> tuple[Obstacle, ...]:
    """Create grid-aligned rectangles reproducibly without overlap."""
    rng = random.Random(seed)
    obstacles: list[Obstacle] = []

    for _ in range(count):
        for _attempt in range(MAX_PLACEMENT_ATTEMPTS):
            width_cells = rng.randint(OBSTACLE_MIN_SIZE_CELLS, OBSTACLE_MAX_SIZE_CELLS)
            height_cells = rng.randint(OBSTACLE_MIN_SIZE_CELLS, OBSTACLE_MAX_SIZE_CELLS)
            left_cell = rng.randint(2, GRID_WIDTH - width_cells - 2)
            bottom_cell = rng.randint(2, GRID_HEIGHT - height_cells - 2)

            candidate: Obstacle = (
                left_cell * GRID_RESOLUTION_M,
                bottom_cell * GRID_RESOLUTION_M,
                width_cells * GRID_RESOLUTION_M,
                height_cells * GRID_RESOLUTION_M,
            )

            if _is_valid_obstacle(candidate, obstacles):
                obstacles.append(candidate)
                break
        else:
            raise RuntimeError("Could not place all obstacles without overlap.")

    return tuple(obstacles)


def _is_valid_obstacle(candidate: Obstacle, existing: list[Obstacle]) -> bool:
    left, bottom, width, height = candidate
    right = left + width
    top = bottom + height

    # Keep a clear patch around the start and goal.
    for point_x, point_y in (START_POSITION_M, GOAL_POSITION_M):
        clear = OBSTACLE_CLEARANCE_M
        overlaps_clear_area = (
            left < point_x + clear
            and right > point_x - clear
            and bottom < point_y + clear
            and top > point_y - clear
        )
        if overlaps_clear_area:
            return False

    # Leave at least one free grid cell between separate rectangles.
    gap = GRID_RESOLUTION_M
    for other_left, other_bottom, other_width, other_height in existing:
        other_right = other_left + other_width
        other_top = other_bottom + other_height
        separated = (
            right + gap <= other_left
            or other_right + gap <= left
            or top + gap <= other_bottom
            or other_top + gap <= bottom
        )
        if not separated:
            return False

    return True


class TrueWorld:
    """Fixed walls and seeded obstacles; used only for physical ray queries."""

    def __init__(self, seed: int = DEFAULT_SEED) -> None:
        self.seed: int = seed
        self.obstacles: tuple[Obstacle, ...] = generate_obstacles(seed, OBSTACLE_COUNT)

    def first_hit_distance(self, pose: Pose2D, relative_angle: float, max_range: float) -> float:
        x, y, robot_angle = pose
        ray_angle = robot_angle + relative_angle

        for step in range(1, math.ceil(max_range / RAY_STEP_M) + 1):
            distance = min(step * RAY_STEP_M, max_range)
            ray_x = x + math.cos(ray_angle) * distance
            ray_y = y + math.sin(ray_angle) * distance

            if self._inside_outer_wall(ray_x, ray_y):
                return distance
            if self._inside_obstacle(ray_x, ray_y):
                return distance

        return max_range

    @staticmethod
    def _inside_outer_wall(x: float, y: float) -> bool:
        return (
            x <= GRID_RESOLUTION_M
            or x >= WORLD_WIDTH_M - GRID_RESOLUTION_M
            or y <= GRID_RESOLUTION_M
            or y >= WORLD_HEIGHT_M - GRID_RESOLUTION_M
        )

    def _inside_obstacle(self, x: float, y: float) -> bool:
        for left, bottom, width, height in self.obstacles:
            if left <= x < left + width and bottom <= y < bottom + height:
                return True
        return False
