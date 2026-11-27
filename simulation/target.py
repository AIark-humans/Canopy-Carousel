"""A target that moves at a constant speed and bounces off the arena walls."""

import math
import random
from dataclasses import dataclass
from typing import Tuple

Position = Tuple[float, float]

TARGET_WIDTH = 0.25
TARGET_HEIGHT = 0.25


def characteristic_dimension(width, height):
    """Combine width and height into one effective size for the camera detection model."""
    mean_squared_dimension = (width ** 2 + height ** 2) / 2.0
    return math.sqrt(mean_squared_dimension)


@dataclass
class Target:
    position: Position
    velocity: Position = (0.0, 0.0)
    width: float = TARGET_WIDTH
    height: float = TARGET_HEIGHT

    @property
    def dc(self):
        return characteristic_dimension(self.width, self.height)

    @classmethod
    def from_drone_speed(cls, position, drone_max_speed, direction, speed_frac=0.5):
        direction_x, direction_y = direction
        direction_length = math.hypot(direction_x, direction_y)
        if direction_length < 1e-9:
            direction_x = 1.0
            direction_y = 0.0
            direction_length = 1.0

        speed = drone_max_speed * speed_frac
        velocity_x = direction_x / direction_length * speed
        velocity_y = direction_y / direction_length * speed
        velocity = (velocity_x, velocity_y)
        return cls(position=position, velocity=velocity)

    def step(self, dt, world_size):
        x, y = self.position
        vx, vy = self.velocity
        x += vx * dt
        y += vy * dt

        # Mirror the extra distance past the wall back into the arena, rather than losing that
        # part of the step.
        if x < 0.0:
            x = -x
            vx = -vx
        elif x > world_size:
            x = 2.0 * world_size - x
            vx = -vx

        if y < 0.0:
            y = -y
            vy = -vy
        elif y > world_size:
            y = 2.0 * world_size - y
            vy = -vy

        self.position = (x, y)
        self.velocity = (vx, vy)


def spawn_target(world_size, drone_max_speed, seed=None):
    """Start the target far enough inside the arena for its full footprint to fit."""
    if seed is not None:
        random.seed(seed)

    half_width = TARGET_WIDTH / 2.0
    half_height = TARGET_HEIGHT / 2.0
    spawn_x = random.uniform(half_width, max(half_width, world_size - half_width))
    spawn_y = random.uniform(half_height, max(half_height, world_size - half_height))
    direction_x = random.uniform(-1.0, 1.0)
    direction_y = random.uniform(-1.0, 1.0)

    # Sampling x and y separately gives slightly more diagonal headings than a uniformly random
    # angle.
    return Target.from_drone_speed(
        position=(spawn_x, spawn_y),
        drone_max_speed=drone_max_speed,
        direction=(direction_x, direction_y))
