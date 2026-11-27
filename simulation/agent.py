"""The Olfati-Saber flocking controller and the camera model used in the simulations."""

import math
import random
from dataclasses import dataclass, field
from typing import Dict, List, Tuple

Position = Tuple[float, float]


def sigma_norm(z, eps):
    """A smooth version of distance used by the Olfati-Saber controller."""
    norm_squared = z[0] * z[0] + z[1] * z[1]
    scaled_length = math.sqrt(1.0 + eps * norm_squared)
    return (scaled_length - 1.0) / eps


def sigma_norm_scalar(distance, eps):
    scaled_length = math.sqrt(1.0 + eps * distance * distance)
    return (scaled_length - 1.0) / eps


def sigma_gradient(z, eps):
    """Gives the direction and strength of the spacing force without dividing by zero at close
    range.
    """
    norm_squared = z[0] * z[0] + z[1] * z[1]
    denominator = math.sqrt(1.0 + eps * norm_squared)
    return (z[0] / denominator, z[1] / denominator)


def bump_function(z, h):
    """Keeps nearby neighbors influential and gradually reduces their influence to zero at the
    range limit.
    """
    if z < 0:
        return 0.0
    if z < h:
        return 1.0
    if z <= 1.0:
        taper_angle = math.pi * (z - h) / (1.0 - h)
        return 0.5 * (1.0 + math.cos(taper_angle))
    return 0.0


def sigma_1(z):
    return z / math.sqrt(1.0 + z * z)


def phi(z, a, b):
    """Shapes the attraction and repulsion force around the desired spacing."""
    gain_difference = a - b
    shift = abs(gain_difference) / math.sqrt(4.0 * a * b)
    sigmoid = sigma_1(z + shift)
    return 0.5 * ((a + b) * sigmoid + gain_difference)


def phi_alpha(z, r_alpha, d_alpha, h, a, b):
    """Turns the spacing force off smoothly as a neighbor approaches the edge of communication
    range.
    """
    neighbor_weight = bump_function(z / r_alpha, h)
    spacing_force = phi(z - d_alpha, a, b)
    return neighbor_weight * spacing_force


def _wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


SENSOR_PX = 640  # Camera width in pixels (GC3-T).
JOHNSON_N50_DETECTION = 0.75  # Resolved cycles needed for a 50% detection chance.
FALSE_POSITIVE_RATE = 0.005  # Per camera reading; equivalent to 0.1 false alarms/s in expectation at 20 Hz.
BEARING_NOISE_STD_DEG = 0.5  # Standard deviation of the bearing error, in degrees.
AGENT_SPEED = 20.0  # Cruise speed in m/s; the target moves at half this speed.


@dataclass
class OlfatiSaberParams:
    """Settings for desired drone spacing, communication range, and steering strength."""

    # Desired spacing is the average of 6,950 unique initial Canopy neighbor pairs,
    # using seeds 0–299, 20 drones, and a 30 m starting square.
    d: float = 4.8317902627656535
    kappa: float = 1.2
    eps: float = 0.1
    a_gain: float = 5.0
    b_gain: float = 5.0
    h_alpha: float = 0.2

    c1_alpha: float = 3.0
    c2_alpha: float = 2 * math.sqrt(3.0)
    c1_gamma: float = 5.0
    c2_gamma: float = 0.6

    r: float = field(init=False)
    d_alpha: float = field(init=False)
    r_alpha: float = field(init=False)

    def __post_init__(self):
        self.r = self.kappa * self.d
        self.d_alpha = sigma_norm_scalar(self.d, self.eps)
        self.r_alpha = sigma_norm_scalar(self.r, self.eps)


@dataclass
class VirtualLeader:
    """An imaginary leader that gives the swarm a shared point to fly toward."""

    position: Position
    velocity: Position = (0.0, 0.0)

    def step(self, dt):
        self.position = (
            self.position[0] + self.velocity[0] * dt,
            self.position[1] + self.velocity[1] * dt,
        )


@dataclass
class Agent:
    """Turning off a drone camera does not stop it from moving or communicating."""

    agent_id: int
    position: Position
    velocity: Position = (0.0, 0.0)
    connections: List[Dict[str, object]] = field(default_factory=list)

    fov_deg: float = 80.0
    sensor_px: int = SENSOR_PX
    n50: float = JOHNSON_N50_DETECTION
    false_positive_rate: float = FALSE_POSITIVE_RATE
    bearing_noise_std_deg: float = BEARING_NOISE_STD_DEG

    active: bool = True
    max_speed: float = AGENT_SPEED


    def send_position_general(self):
        return {"agent_id": self.agent_id, "position": self.position}

    def update_connectivity(self, agents, r):
        self.connections = []
        for other in agents:
            if other.agent_id == self.agent_id:
                continue
            dx = other.position[0] - self.position[0]
            dy = other.position[1] - self.position[1]
            distance = math.hypot(dx, dy)
            if distance < r:
                self.connections.append(
                    {
                        "agent_id": other.agent_id,
                        "position": other.position,
                    })

    def alpha_control(self, agents, params):
        """Steer away from or toward neighbors to maintain spacing, and try to match their
        velocity.
        """
        agent_map = {agent.agent_id: agent for agent in agents}
        control_x = 0.0
        control_y = 0.0

        for connection in self.connections:
            neighbor_id = int(connection["agent_id"])
            neighbor = agent_map.get(neighbor_id)
            if neighbor is None:
                continue

            position_offset = (
                neighbor.position[0] - self.position[0],
                neighbor.position[1] - self.position[1],
            )
            # The smooth distance and gradient keep the spacing force well behaved at very small
            # distances.
            sigma_distance = sigma_norm(position_offset, params.eps)
            gradient_x, gradient_y = sigma_gradient(position_offset, params.eps)
            spacing_force = phi_alpha(
                sigma_distance,
                params.r_alpha,
                params.d_alpha,
                params.h_alpha,
                params.a_gain,
                params.b_gain)
            control_x += params.c1_alpha * spacing_force * gradient_x
            control_y += params.c1_alpha * spacing_force * gradient_y

            # Distant neighbors also have less influence on velocity matching.
            neighbor_weight = bump_function(sigma_distance / params.r_alpha, params.h_alpha)
            velocity_offset_x = neighbor.velocity[0] - self.velocity[0]
            velocity_offset_y = neighbor.velocity[1] - self.velocity[1]
            control_x += params.c2_alpha * neighbor_weight * velocity_offset_x
            control_y += params.c2_alpha * neighbor_weight * velocity_offset_y

        return (control_x, control_y)

    def gamma_control(self, leader, params):
        """Pull the drone toward the shared leader while damping relative motion."""
        position_offset_x = self.position[0] - leader.position[0]
        position_offset_y = self.position[1] - leader.position[1]
        velocity_offset_x = self.velocity[0] - leader.velocity[0]
        velocity_offset_y = self.velocity[1] - leader.velocity[1]

        control_x = (
            -params.c1_gamma * position_offset_x
            - params.c2_gamma * velocity_offset_x
        )
        control_y = (
            -params.c1_gamma * position_offset_y
            - params.c2_gamma * velocity_offset_y
        )
        return (control_x, control_y)

    def compute_control(self, agents, leader, params):
        alpha_x, alpha_y = self.alpha_control(agents, params)
        gamma_x, gamma_y = self.gamma_control(leader, params)
        return (alpha_x + gamma_x, alpha_y + gamma_y)

    def step(self, control, dt, max_speed=None):
        """Update velocity first, then move at the fixed cruise speed."""
        if max_speed is None:
            cruise_speed = self.max_speed
        else:
            cruise_speed = max_speed

        new_velocity_x = self.velocity[0] + control[0] * dt
        new_velocity_y = self.velocity[1] + control[1] * dt

        speed_squared = new_velocity_x * new_velocity_x + new_velocity_y * new_velocity_y
        speed = speed_squared ** 0.5
        if speed > 1e-9:
            scale = cruise_speed / speed
            new_velocity_x *= scale
            new_velocity_y *= scale
        else:
            new_velocity_x = cruise_speed
            new_velocity_y = 0.0

        self.velocity = (new_velocity_x, new_velocity_y)
        self.position = (
            self.position[0] + new_velocity_x * dt,
            self.position[1] + new_velocity_y * dt,
        )


    def heading(self):
        """A stationary drone has no defined camera direction."""
        vx, vy = self.velocity
        if vx == 0.0 and vy == 0.0:
            return None
        return math.atan2(vy, vx)

    def bearing_to(self, point):
        dx = point[0] - self.position[0]
        dy = point[1] - self.position[1]
        return math.atan2(dy, dx)

    def distance_to(self, point):
        offset_x = point[0] - self.position[0]
        offset_y = point[1] - self.position[1]
        return math.hypot(offset_x, offset_y)

    def can_see(self, point):
        """Only checks whether the target is in view, not whether the camera can resolve it."""
        if not self.active:
            return False
        heading = self.heading()
        if heading is None:
            return False
        bearing = self.bearing_to(point)
        off_axis_angle = abs(_wrap_angle(bearing - heading))
        half_field_of_view = math.radians(self.fov_deg) / 2.0
        return off_axis_angle <= half_field_of_view

    def ground_sample_distance(self, distance):
        """Approximate the real-world width covered by one camera pixel at this distance."""
        if distance <= 0.0:
            return 0.0
        half_pixel_angle = math.radians(self.fov_deg) / (2.0 * self.sensor_px)
        return 2.0 * distance * math.tan(half_pixel_angle)

    def detection_probability(self, distance, target_dc):
        """Use the Johnson detection model to estimate whether the target is large enough in the
        image to be noticed.
        """
        if not self.active:
            return 0.0
        sample_distance = self.ground_sample_distance(distance)
        if sample_distance <= 1e-9:
            return 1.0

        resolved_cycles = target_dc / (2.0 * sample_distance)
        if resolved_cycles <= 0.0:
            return 0.0

        ratio = resolved_cycles / self.n50
        exponent = 2.7 + 0.7 * ratio
        # Work with log odds so very large powers in the Johnson formula do not overflow.
        log_odds = exponent * math.log(ratio)
        if log_odds >= 0.0:
            inverse_odds = math.exp(-log_odds)
            return 1.0 / (1.0 + inverse_odds)

        odds = math.exp(log_odds)
        return odds / (1.0 + odds)

    def roll_false_positive(self):
        if not self.active or self.heading() is None:
            return False
        return random.random() < self.false_positive_rate

    def random_point_in_view(self, max_range):
        """Sample an angle and distance independently; this is not uniform over the area of the
        viewing cone.
        """
        if not self.active:
            return None
        heading = self.heading()
        if heading is None:
            return None
        half_fov = math.radians(self.fov_deg) / 2.0
        bearing = heading + random.uniform(-half_fov, half_fov)
        r = random.uniform(0.0, max_range)
        return (
            self.position[0] + r * math.cos(bearing),
            self.position[1] + r * math.sin(bearing),
        )

    def random_bearing_in_view(self):
        if not self.active:
            return None
        heading = self.heading()
        if heading is None:
            return None
        half_fov = math.radians(self.fov_deg) / 2.0
        return heading + random.uniform(-half_fov, half_fov)
