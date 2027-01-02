import argparse

import pygame

from constants import (
    COMMAND_ANGULAR_SPEED_RAD_S,
    COMMAND_LINEAR_SPEED_MPS,
    DEFAULT_SEED,
    MAP_LEFT_PX,
    MAP_TOP_PX,
    SENSOR_RAY_COUNT,
    SENSOR_RANGE_M,
    START_POSITION_M,
    WINDOW_HEIGHT,
    WINDOW_WIDTH,
    WORLD_LEFT_PX,
)
from map_view import MapView
from occupancy_grid import OccupancyGrid
from robot import DifferentialDriveRobot, forward_kinematics
from world import TrueWorld


RAY_ANGLES: tuple[float, ...] = tuple(
    -0.6 + index * (1.2 / (SENSOR_RAY_COUNT - 1))
    for index in range(SENSOR_RAY_COUNT)
)


def main(seed: int = DEFAULT_SEED) -> None:
    print(f"Seed: {seed}")
    pygame.init()
    screen = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
    pygame.display.set_caption("Autonomous Robot - Kinematics Demo (R1)")
    clock = pygame.time.Clock()
    font = pygame.font.SysFont(None, 24)

    true_world = TrueWorld(seed)
    occupancy_grid = OccupancyGrid()
    map_view = MapView()
    robot = DifferentialDriveRobot(START_POSITION_M[0], START_POSITION_M[1], 0.0)
    running = True

    while running:
        dt = min(clock.tick(30) / 1000.0, 0.05)

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

        # Compute wanted (v, omega) from keyboard, then convert to wheel speeds via IK.
        keys = pygame.key.get_pressed()
        linear_cmd = 0.0
        angular_cmd = 0.0
        if keys[pygame.K_w] or keys[pygame.K_UP]:
            linear_cmd += COMMAND_LINEAR_SPEED_MPS
        if keys[pygame.K_s] or keys[pygame.K_DOWN]:
            linear_cmd -= COMMAND_LINEAR_SPEED_MPS
        if keys[pygame.K_a] or keys[pygame.K_LEFT]:
            angular_cmd += COMMAND_ANGULAR_SPEED_RAD_S
        if keys[pygame.K_d] or keys[pygame.K_RIGHT]:
            angular_cmd -= COMMAND_ANGULAR_SPEED_RAD_S

        robot.set_velocity(linear_cmd, angular_cmd)
        pose_tuple = robot.step(dt)

        # Sense and update the robot's occupancy grid.
        hit_distances = tuple(
            true_world.first_hit_distance(pose_tuple, angle, SENSOR_RANGE_M)
            for angle in RAY_ANGLES
        )
        for angle, hit_distance in zip(RAY_ANGLES, hit_distances):
            occupancy_grid.mark_ray(pose_tuple, angle, hit_distance, SENSOR_RANGE_M)

        # Draw world, grid, and live telemetry.
        v_actual, w_actual = forward_kinematics(robot.v_left, robot.v_right, robot.wheel_base)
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

        telemetry = (
            f"Pose: x={robot.x:.2f}m, y={robot.y:.2f}m, th={robot.theta:.2f}rad  |  "
            f"vL={robot.v_left:.2f}, vR={robot.v_right:.2f} m/s  |  "
            f"v={v_actual:.2f} m/s, w={w_actual:.2f} rad/s"
        )
        odom_text = (
            f"Odom: x={robot.odom_x:.2f}m, y={robot.odom_y:.2f}m, th={robot.odom_theta:.2f}rad  |  "
            f"ticksL={robot.encoder_ticks_left:.0f}, ticksR={robot.encoder_ticks_right:.0f}"
        )
        
        screen.blit(font.render(odom_text, True, (180, 60, 20)), (30, 470))
        legend = "Map: dark = occupied, gray = unknown, white = free"
        instructions = "Drive: W/A/S/D or Arrow keys | Close window to quit"
        screen.blit(font.render(telemetry, True, (20, 80, 160)), (30, 440))
        screen.blit(font.render(legend, True, (0, 0, 0)), (MAP_LEFT_PX, 410))
        screen.blit(font.render(instructions, True, (0, 0, 0)), (30, 550))
        pygame.display.flip()

    pygame.quit()


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run the differential-drive robot demo.")
    parser.add_argument("--seed", type=int, default=DEFAULT_SEED, help="Seed for obstacle placement.")
    return parser.parse_args()


if __name__ == "__main__":
    arguments = _parse_args()
    main(seed=arguments.seed)