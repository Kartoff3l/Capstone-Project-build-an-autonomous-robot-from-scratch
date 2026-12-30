# Pygame rendering for the true world and the robot map.
import math

import pygame

from constants import (
    FREE,
    GOAL_POSITION_M,
    GRID_HEIGHT,
    GRID_WIDTH,
    MAP_PIXEL_HEIGHT,
    MAP_PIXEL_WIDTH,
    OCCUPIED,
    START_POSITION_M,
    UNKNOWN,
    WORLD_HEIGHT_M,
    WORLD_PIXEL_HEIGHT,
    WORLD_PIXEL_WIDTH,
    WORLD_WIDTH_M,
)
from occupancy_grid import OccupancyGrid
from world import Pose2D, TrueWorld


def world_to_screen(
    x: float,
    y: float,
    left: int,
    top: int,
    width: int,
    height: int,
) -> tuple[int, int]:
    screen_x = left + int(x / WORLD_WIDTH_M * width)
    screen_y = top + int((WORLD_HEIGHT_M - y) / WORLD_HEIGHT_M * height)
    return screen_x, screen_y


class MapView:
    def draw_grid(
        self,
        screen: pygame.Surface,
        occupancy_grid: OccupancyGrid,
        left: int,
        top: int,
    ) -> None:
        cell_width = MAP_PIXEL_WIDTH / GRID_WIDTH
        cell_height = MAP_PIXEL_HEIGHT / GRID_HEIGHT
        colors = {
            UNKNOWN: (220, 220, 220),
            FREE: (245, 245, 245),
            OCCUPIED: (60, 60, 60),
        }

        for row in range(GRID_HEIGHT):
            for col in range(GRID_WIDTH):
                cell_left = int(left + col * cell_width)
                cell_top = int(top + row * cell_height)
                width = max(1, int((col + 1) * cell_width) - int(col * cell_width))
                height = max(1, int((row + 1) * cell_height) - int(row * cell_height))
                pygame.draw.rect(
                    screen,
                    colors[int(occupancy_grid.grid[row, col])],
                    pygame.Rect(cell_left, cell_top, width, height),
                )

        for col in range(GRID_WIDTH + 1):
            x = int(left + col * cell_width)
            pygame.draw.line(screen, (200, 200, 200), (x, top), (x, top + MAP_PIXEL_HEIGHT), 1)
        for row in range(GRID_HEIGHT + 1):
            y = int(top + row * cell_height)
            pygame.draw.line(screen, (200, 200, 200), (left, y), (left + MAP_PIXEL_WIDTH, y), 1)

        self._draw_start_and_goal(screen, left, top, MAP_PIXEL_WIDTH, MAP_PIXEL_HEIGHT)

    def draw_true_world(
        self,
        screen: pygame.Surface,
        true_world: TrueWorld,
        pose: Pose2D,
        left: int,
        top: int,
        ray_angles: tuple[float, ...],
        hit_distances: tuple[float, ...],
    ) -> None:
        pygame.draw.rect(
            screen,
            (240, 240, 240),
            (left, top, WORLD_PIXEL_WIDTH, WORLD_PIXEL_HEIGHT),
        )

        wall_x = max(1, round(WORLD_PIXEL_WIDTH / WORLD_WIDTH_M * 0.1))
        wall_y = max(1, round(WORLD_PIXEL_HEIGHT / WORLD_HEIGHT_M * 0.1))
        pygame.draw.rect(screen, (50, 50, 50), (left, top, WORLD_PIXEL_WIDTH, wall_y))
        pygame.draw.rect(
            screen,
            (50, 50, 50),
            (left, top + WORLD_PIXEL_HEIGHT - wall_y, WORLD_PIXEL_WIDTH, wall_y),
        )
        pygame.draw.rect(screen, (50, 50, 50), (left, top, wall_x, WORLD_PIXEL_HEIGHT))
        pygame.draw.rect(
            screen,
            (50, 50, 50),
            (left + WORLD_PIXEL_WIDTH - wall_x, top, wall_x, WORLD_PIXEL_HEIGHT),
        )

        for obstacle_left, obstacle_bottom, width, height in true_world.obstacles:
            screen_left, screen_top = world_to_screen(
                obstacle_left,
                obstacle_bottom + height,
                left,
                top,
                WORLD_PIXEL_WIDTH,
                WORLD_PIXEL_HEIGHT,
            )
            obstacle_width = round(width / WORLD_WIDTH_M * WORLD_PIXEL_WIDTH)
            obstacle_height = round(height / WORLD_HEIGHT_M * WORLD_PIXEL_HEIGHT)
            pygame.draw.rect(
                screen,
                (30, 30, 30),
                (screen_left, screen_top, obstacle_width, obstacle_height),
            )

        for angle, distance in zip(ray_angles, hit_distances):
            ray_angle = pose[2] + angle
            end_x = pose[0] + math.cos(ray_angle) * distance
            end_y = pose[1] + math.sin(ray_angle) * distance
            start_screen = world_to_screen(
                pose[0], pose[1], left, top, WORLD_PIXEL_WIDTH, WORLD_PIXEL_HEIGHT
            )
            end_screen = world_to_screen(
                end_x, end_y, left, top, WORLD_PIXEL_WIDTH, WORLD_PIXEL_HEIGHT
            )
            pygame.draw.line(screen, (220, 30, 30), start_screen, end_screen, 1)

        pose_screen = world_to_screen(
            pose[0], pose[1], left, top, WORLD_PIXEL_WIDTH, WORLD_PIXEL_HEIGHT
        )
        pygame.draw.circle(screen, (20, 120, 220), pose_screen, 6)
        heading_x = pose_screen[0] + math.cos(pose[2]) * 18
        heading_y = pose_screen[1] - math.sin(pose[2]) * 18
        pygame.draw.line(screen, (20, 120, 220), pose_screen, (heading_x, heading_y), 3)
        self._draw_start_and_goal(screen, left, top, WORLD_PIXEL_WIDTH, WORLD_PIXEL_HEIGHT)

    def _draw_start_and_goal(
        self,
        screen: pygame.Surface,
        left: int,
        top: int,
        width: int,
        height: int,
    ) -> None:
        start = world_to_screen(*START_POSITION_M, left, top, width, height)
        goal = world_to_screen(*GOAL_POSITION_M, left, top, width, height)
        pygame.draw.circle(screen, (20, 150, 50), start, 7, 2)
        pygame.draw.circle(screen, (190, 40, 150), goal, 7, 2)
