from typing import Final

WORLD_WIDTH_M: Final[float] = 12.0
WORLD_HEIGHT_M: Final[float] = 8.0
GRID_RESOLUTION_M: Final[float] = 0.1
GRID_WIDTH: Final[int] = int(WORLD_WIDTH_M / GRID_RESOLUTION_M)
GRID_HEIGHT: Final[int] = int(WORLD_HEIGHT_M / GRID_RESOLUTION_M)

UNKNOWN: Final[int] = 0
FREE: Final[int] = 1
OCCUPIED: Final[int] = 2

START_POSITION_M: Final[tuple[float, float]] = (1.0, 1.0)
GOAL_POSITION_M: Final[tuple[float, float]] = (11.0, 7.0)
DEFAULT_SEED: Final[int] = 42
OBSTACLE_COUNT: Final[int] = 8
OBSTACLE_CLEARANCE_M: Final[float] = 0.6
OBSTACLE_MIN_SIZE_CELLS: Final[int] = 5
OBSTACLE_MAX_SIZE_CELLS: Final[int] = 12

WINDOW_WIDTH: Final[int] = 1080
WINDOW_HEIGHT: Final[int] = 580
WORLD_PIXEL_WIDTH: Final[int] = 480
WORLD_PIXEL_HEIGHT: Final[int] = 320
MAP_PIXEL_WIDTH: Final[int] = 480
MAP_PIXEL_HEIGHT: Final[int] = 320
SENSOR_RANGE_M: Final[float] = 3.0
SENSOR_RAY_COUNT: Final[int] = 9

WORLD_LEFT_PX: Final[int] = 30
MAP_LEFT_PX: Final[int] = 570
MAP_TOP_PX: Final[int] = 70

# define constants for robot's size & speed limits
# L: distance between right_wheel--><---left wheel
WHEEL_BASE_M: Final[float] = 0.30
# l = L/2 (for future collision checks)
ROBOT_RADIUS_M: Final[float] = 0.15
# speed cap
MAX_WHEEL_SPEED_MPS: Final[float] = 1.5
# turn speed cap
COMMAND_LINEAR_SPEED_MPS: Final[float] = 0.8
COMMAND_ANGULAR_SPEED_RAD_S: Final[float] = 1.6
# wheel radius
WHEEL_RADIUS_M: Final[float] = 0.05

MAX_WHEEL_ANGULAR_SPEED_RAD_S: Final[float] = MAX_WHEEL_SPEED_MPS / WHEEL_RADIUS_M

ENCODER_TICKS_PER_REV: Final[int] = 360
ENCODER_NOISE_STD_MPS: Final[float] = 0.05
ENCODER_SEED: Final[int] = 123