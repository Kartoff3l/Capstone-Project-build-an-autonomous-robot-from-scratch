import argparse

import pygame

from constants import (
    DEFAULT_SEED,
    GRID_RESOLUTION_M,
    MAP_LEFT_PX,
    MAP_TOP_PX,
    SENSOR_RAY_COUNT,
    SENSOR_RANGE_M,
    START_POSITION_M,
    WINDOW_HEIGHT,
    WINDOW_WIDTH,
    WORLD_HEIGHT_M,
    WORLD_LEFT_PX,
    WORLD_PIXEL_HEIGHT,
    WORLD_PIXEL_WIDTH,
    WORLD_WIDTH_M,
)
from map_view import MapView
from occupancy_grid import OccupancyGrid
from world import Pose2D, TrueWorld


RAY_ANGLES: tuple[float, ...] = tuple(
    -0.6 + index * (1.2 / (SENSOR_RAY_COUNT - 1))
    for index in range(SENSOR_RAY_COUNT)
)


def main(seed: int = DEFAULT_SEED) -> None:
    print(f"Seed: {seed}")
    pygame.init()
    screen = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
    pygame.display.set_caption("Minimum Map Demo")
    clock = pygame.time.Clock()
    font = pygame.font.SysFont(None, 24)

    true_world = TrueWorld(seed)
    occupancy_grid = OccupancyGrid()
    map_view = MapView()
    pose: list[float] = [START_POSITION_M[0], START_POSITION_M[1], 0.0]
    running = True

    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.MOUSEBUTTONDOWN:
                mouse_x, mouse_y = event.pos
                inside_world = (
                    WORLD_LEFT_PX <= mouse_x <= WORLD_LEFT_PX + WORLD_PIXEL_WIDTH
                    and MAP_TOP_PX <= mouse_y <= MAP_TOP_PX + WORLD_PIXEL_HEIGHT
                )
                if inside_world:
                    pose[0] = (mouse_x - WORLD_LEFT_PX) / WORLD_PIXEL_WIDTH * WORLD_WIDTH_M
                    pose[1] = (
                        MAP_TOP_PX + WORLD_PIXEL_HEIGHT - mouse_y
                    ) / WORLD_PIXEL_HEIGHT * WORLD_HEIGHT_M
                    pose[0] = min(
                        max(pose[0], GRID_RESOLUTION_M * 1.5),
                        WORLD_WIDTH_M - GRID_RESOLUTION_M * 1.5,
                    )
                    pose[1] = min(
                        max(pose[1], GRID_RESOLUTION_M * 1.5),
                        WORLD_HEIGHT_M - GRID_RESOLUTION_M * 1.5,
                    )

        keys = pygame.key.get_pressed()
        if keys[pygame.K_LEFT]:
            pose[2] += 0.03
        if keys[pygame.K_RIGHT]:
            pose[2] -= 0.03

        pose_tuple: Pose2D = (pose[0], pose[1], pose[2])
        hit_distances = tuple(
            true_world.first_hit_distance(pose_tuple, angle, SENSOR_RANGE_M)
            for angle in RAY_ANGLES
        )
        for angle, hit_distance in zip(RAY_ANGLES, hit_distances):
            occupancy_grid.mark_ray(pose_tuple, angle, hit_distance, SENSOR_RANGE_M)

        screen.fill((255, 255, 255))
        screen.blit(font.render("True world", True, (0, 0, 0)), (WORLD_LEFT_PX, 35))
        screen.blit(font.render("Robot occupancy grid", True, (0, 0, 0)), (MAP_LEFT_PX, 35))
        screen.blit(font.render(f"Seed: {seed}", True, (0, 0, 0)), (930, 35))

        map_view.draw_true_world(
            screen,
            true_world,
            pose_tuple,
            WORLD_LEFT_PX,
            MAP_TOP_PX,
            RAY_ANGLES,
            hit_distances,
        )
        map_view.draw_grid(screen, occupancy_grid, MAP_LEFT_PX, MAP_TOP_PX)

        legend = "Map: dark = occupied, gray = unknown, white = free"
        instructions = "Click world to move test pose | Left/Right rotate | Close window to quit"
        screen.blit(font.render(legend, True, (0, 0, 0)), (MAP_LEFT_PX, 410))
        screen.blit(font.render(instructions, True, (0, 0, 0)), (30, 550))
        pygame.display.flip()
        clock.tick(30)

    pygame.quit()


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run the occupancy-map demo.")
    parser.add_argument("--seed", type=int, default=DEFAULT_SEED, help="Seed for obstacle placement.")
    return parser.parse_args()


if __name__ == "__main__":
    arguments = _parse_args()
    main(seed=arguments.seed)
