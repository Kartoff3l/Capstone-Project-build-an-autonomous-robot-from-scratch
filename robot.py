"""Differential-drive kinematics and robot state (R1)."""

import math

from constants import MAX_WHEEL_SPEED_MPS, WHEEL_BASE_M
from world import Pose2D


def wrap_angle(angle: float) -> float:
    """Normalize an angle to [-pi, pi] radians."""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp_wheel_speeds(
    v_left: float,
    v_right: float,
    max_speed: float = MAX_WHEEL_SPEED_MPS,
) -> tuple[float, float]:
    """Clamp both wheel linear speeds to [-max_speed, max_speed]."""
    clamped_left = max(-max_speed, min(max_speed, v_left))
    clamped_right = max(-max_speed, min(max_speed, v_right))
    return clamped_left, clamped_right


def forward_kinematics(
    v_left: float,
    v_right: float,
    wheel_base: float = WHEEL_BASE_M,
) -> tuple[float, float]:
    """Convert wheel linear speeds (m/s) to robot (linear_vel, angular_vel)."""
    linear_vel = 0.5 * (v_right + v_left)
    angular_vel = (v_right - v_left) / wheel_base
    return linear_vel, angular_vel


def inverse_kinematics(
    linear_vel: float,
    angular_vel: float,
    wheel_base: float = WHEEL_BASE_M,
) -> tuple[float, float]:
    """Convert desired (linear_vel, angular_vel) to wheel linear speeds (v_left, v_right)."""
    half_turn = 0.5 * angular_vel * wheel_base
    v_left = linear_vel - half_turn
    v_right = linear_vel + half_turn
    return v_left, v_right


class DifferentialDriveRobot:
    """Simulated differential-drive robot driven strictly by wheel speeds."""

    def __init__(
        self,
        x: float,
        y: float,
        theta: float = 0.0,
        wheel_base: float = WHEEL_BASE_M,
        max_wheel_speed: float = MAX_WHEEL_SPEED_MPS,
    ) -> None:
        self.x: float = x
        self.y: float = y
        self.theta: float = wrap_angle(theta)
        self.wheel_base: float = wheel_base
        self.max_wheel_speed: float = max_wheel_speed
        self.v_left: float = 0.0
        self.v_right: float = 0.0

    @property
    def pose(self) -> Pose2D:
        """Current (x, y, theta) pose in metres and radians."""
        return (self.x, self.y, self.theta)

    def set_wheel_speeds(self, v_left: float, v_right: float) -> None:
        """Set left and right wheel speeds directly (m/s), clamped to motor limits."""
        self.v_left, self.v_right = clamp_wheel_speeds(
            v_left, v_right, self.max_wheel_speed
        )

    def set_velocity(self, linear_vel: float, angular_vel: float) -> None:
        """Use inverse kinematics to convert (v, omega) into wheel speeds."""
        v_left, v_right = inverse_kinematics(
            linear_vel, angular_vel, self.wheel_base
        )
        self.set_wheel_speeds(v_left, v_right)

    def step(self, dt: float) -> Pose2D:
        """Advance the robot pose by dt seconds using forward kinematics."""
        linear_vel, angular_vel = forward_kinematics(
            self.v_left, self.v_right, self.wheel_base
        )
        self.x += linear_vel * math.cos(self.theta) * dt
        self.y += linear_vel * math.sin(self.theta) * dt
        self.theta = wrap_angle(self.theta + angular_vel * dt)
        return self.pose