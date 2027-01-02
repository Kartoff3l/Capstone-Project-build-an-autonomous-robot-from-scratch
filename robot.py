"""Differential-drive kinematics and robot state (R1)."""

import math
import random
# import constants: 1) max wheel speed 2) L
from constants import (
    ENCODER_NOISE_STD_MPS,
    ENCODER_SEED,
    ENCODER_TICKS_PER_REV,
    MAX_WHEEL_SPEED_MPS,
    WHEEL_BASE_M,
    WHEEL_RADIUS_M,
)
from dataclasses import dataclass
from world import Pose2D

@dataclass(frozen=True)
class RobotState:
    """a Snapshot of ground-truth and odometry data"""
    true_pose: Pose2D
    odometry_pose: Pose2D
    v_left: float
    v_right: float
    measured_v_left: float
    measured_v_right: float
    encoder_ticks_left: float
    encoder_ticks_right: float

def wrap_angle(angle: float) -> float:
    """Normalize an angle to [-pi, pi] radians."""
    return math.atan2(math.sin(angle), math.cos(angle))

# ensure neither wheels exceeds - MAX_SPEED backwards or + MAX_SPEED forwards
def clamp_wheel_speeds(
    v_left: float,
    v_right: float,
    max_speed: float = MAX_WHEEL_SPEED_MPS,
    ) -> tuple[float, float]:
    """Clamp both wheel linear speeds to [-max_speed, max_speed]."""
    clamped_left = max(-max_speed, min(max_speed, v_left))
    clamped_right = max(-max_speed, min(max_speed, v_right))    # why (max -) and (min +)
    return clamped_left, clamped_right

def wheel_angular_to_linear(
    omega_left: float,
    omega_right: float,
    wheel_radius: float = WHEEL_RADIUS_M,
) -> tuple[float, float]:
    """Convert wheel angular velocities (rad/s) to linear wheel speeds (m/s)."""
    return omega_left * wheel_radius, omega_right * wheel_radius

# take wheel speed -> determines how the robot moves foward/backward (w/ an angle or not)
def forward_kinematics(
    v_left: float,
    v_right: float,
    wheel_base: float = WHEEL_BASE_M,
) -> tuple[float, float]:
    """Convert wheel linear speeds (m/s) to robot (linear_vel, angular_vel)."""
    linear_vel = 0.5 * (v_right + v_left)
    angular_vel = (v_right - v_left) / wheel_base
    return linear_vel, angular_vel

# 
def angular_to_robot_velocity(
    omega_left: float,
    omega_right: float,
    wheel_radius: float = WHEEL_RADIUS_M,
    wheel_base: float = WHEEL_BASE_M,
) -> tuple[float, float]:
    """Convert wheel angular velocities (rad/s) directly to robot (v, w)."""
    v_left, v_right = wheel_angular_to_linear(omega_left, omega_right, wheel_radius)
    return forward_kinematics(v_left, v_right, wheel_base)


# determine the required wheel speed (v_L, v_R) for a specific desired motion (v, w)
def inverse_kinematics(
        linear_vel: float,
        angular_vel: float,
        wheel_base: float = WHEEL_BASE_M, # const
    ) -> tuple[float, float]:
    """Convert desired (linear_vel, angular_vel) --> wheel linear speeds (v_left, v_right)."""
    half_turn = 0.5 * angular_vel * wheel_base
    v_left = linear_vel - half_turn
    v_right = linear_vel + half_turn
    return v_left, v_right


class DifferentialDriveRobot:
    """Simulated differential-drive robot driven strictly by wheel speeds."""

    def __init__(
        self,
        # the robot's current POSE (x, y, theta)
        x: float,
        y: float,
        theta: float = 0.0,
        wheel_base: float = WHEEL_BASE_M,
        wheel_radius: float = WHEEL_RADIUS_M,
        max_wheel_speed: float = MAX_WHEEL_SPEED_MPS,

        ticks_per_rev: int = ENCODER_TICKS_PER_REV,
        encoder_noise_std: float = ENCODER_NOISE_STD_MPS,
        noise_seed: int = ENCODER_SEED,
    ) -> None:
        # Ground-truth pose (only the physics world knows)
        self.x: float = x
        self.y: float = y
        self.theta: float = wrap_angle(theta)

        # Odometry-estimated pose (dead reckoning from noisy encoders)
        self.odom_x: float = x
        self.odom_y: float = y
        self.odom_theta: float = wrap_angle(theta)

        # Physical parameters
        self.wheel_base: float = wheel_base
        self.wheel_radius: float = wheel_radius
        self.max_wheel_speed: float = max_wheel_speed
        
        self.ticks_per_rev: int = ticks_per_rev
        self.encoder_noise_std: float = encoder_noise_std
        self._rng: random.Random = random.Random(noise_seed)

        # # True & measured wheel speeds (m/s)
        self.v_left: float = 0.0
        self.v_right: float = 0.0
        self.measured_v_left: float = 0.0
        self.measured_v_right: float = 0.0

        # Cumulative wheel rotation (rad) and encoder ticks
        self.wheel_angle_left: float = 0.0
        self.wheel_angle_right: float = 0.0
        self.encoder_ticks_left: float = 0.0
        self.encoder_ticks_right: float = 0.0

    @property
    def pose(self) -> Pose2D:   # a read-only shortcut
        """return current (x, y, theta) as a Pose2D tuple -> robot's pose in metres and radians."""
        return (self.x, self.y, self.theta)

    @property
    def odometry_pose(self) -> Pose2D:
        """Current estimated (x, y, theta) pose from wheel odometry."""
        return (self.odom_x, self.odom_y, self.odom_theta)

    def get_state(self) -> RobotState:
        """Return ground-truth pose, odometry pose, and wheel speeds."""
        return RobotState(
            true_pose=self.pose,
            odometry_pose=self.odometry_pose,
            v_left=self.v_left,
            v_right=self.v_right,
            measured_v_left=self.measured_v_left,
            measured_v_right=self.measured_v_right,
            encoder_ticks_left=self.encoder_ticks_left,
            encoder_ticks_right=self.encoder_ticks_right,
        )

    def set_wheel_speeds(self, v_left: float, v_right: float) -> None:
        """Set left and right wheel speeds directly (m/s), cap at MAX_SPEED limit"""
        self.v_left, self.v_right = clamp_wheel_speeds(
            v_left, v_right, self.max_wheel_speed
        )

    def set_wheel_angular_velocities(
        self, omega_left: float, omega_right: float
    ) -> None:
        """Set left and right wheel angular velocities (rad/s)."""
        v_left, v_right = wheel_angular_to_linear(
            omega_left, omega_right, self.wheel_radius
        )
        self.set_wheel_speeds(v_left, v_right)

    def set_velocity(self, linear_vel: float, angular_vel: float) -> None:
        """Use inverse kinematics to convert (v, w) --> wheel speeds."""
        v_left, v_right = inverse_kinematics(
            linear_vel, angular_vel, self.wheel_base
        ) # -> convert -> set speed
        self.set_wheel_speeds(v_left, v_right)

    def _simulate_encoders(self, dt: float) -> tuple[float, float]:
        """Update wheel rotation/ticks and return noisy measured wheel speeds."""
        ticks_per_rad = self.ticks_per_rev / (2.0 * math.pi)

        if abs(self.v_left) > 1e-6:
            self.measured_v_left = self.v_left + self._rng.gauss(
                0.0, self.encoder_noise_std
            )
        else:
            self.measured_v_left = 0.0

        if abs(self.v_right) > 1e-6:
            self.measured_v_right = self.v_right + self._rng.gauss(
                0.0, self.encoder_noise_std
            )
        else:
            self.measured_v_right = 0.0

        d_angle_left = (self.measured_v_left / self.wheel_radius) * dt
        d_angle_right = (self.measured_v_right / self.wheel_radius) * dt
        self.wheel_angle_left += d_angle_left
        self.wheel_angle_right += d_angle_right
        self.encoder_ticks_left += d_angle_left * ticks_per_rad
        self.encoder_ticks_right += d_angle_right * ticks_per_rad

        return self.measured_v_left, self.measured_v_right

    def step(self, dt: float) -> Pose2D:
        """Advance ground-truth pose and noisy odometry estimate by dt seconds."""
        # 1. Update ground-truth pose from true wheel speeds
        v_true, w_true = forward_kinematics(
            self.v_left, self.v_right, self.wheel_base
        )
        self.x += v_true * math.cos(self.theta) * dt
        self.y += v_true * math.sin(self.theta) * dt
        self.theta = wrap_angle(self.theta + w_true * dt)

        # 2. Simulate noisy wheel encoders
        v_left_meas, v_right_meas = self._simulate_encoders(dt)

        # 3. Dead-reckoning odometry update from noisy encoder readings
        v_odom, w_odom = forward_kinematics(
            v_left_meas, v_right_meas, self.wheel_base
        )
        self.odom_x += v_odom * math.cos(self.odom_theta) * dt
        self.odom_y += v_odom * math.sin(self.odom_theta) * dt
        self.odom_theta = wrap_angle(self.odom_theta + w_odom * dt)

        return self.pose