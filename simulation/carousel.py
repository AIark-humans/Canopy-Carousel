"""Carousel shares a target estimate (the parcel) and rotates camera duty among group leaders
(roots), using Canopy's initial neighbor network.
"""

from __future__ import annotations

import math
import random
import warnings
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

from canopy_agent import AGENT_SPEED, CanopyAgent
from canopy_simulation import (
    QUERY_RADIUS,
    R_MAX,
    _RootBearingLockTracker,
    build_local_connections,
    exchange_root_motion,
)
from simulation import (
    LOCK_SOURCE_HELD_PREFIX,
    LOCK_SOURCE_NONE,
    LockObservation,
    _bearing_sources,
    _intersection_points,
    _triangulate_classified,
    collect_swarm_bearings,
)
from target import Target


Position = Tuple[float, float]

SIGHT_LOOKAHEAD_M = 120.0  # Initial distance guess when only a direction is known.
MIN_RAY_AHEAD_M = 5.0  # Keep projected estimates in front of the camera.
TRACK_CORRECTION_GAIN = 0.65  # Move this fraction of the way toward a new position measurement.
TRACK_VELOCITY_GAIN = 0.15  # Blend a small amount of newly estimated velocity into the old velocity.
MAX_TRACK_SPEED_MPS = 15.0  # Limit estimated target speed; the simulated target moves at 10 m/s.
TRACK_INNOVATION_GATE_M = 35.0  # Ignore measurements that disagree too much with the predicted position.
TRACK_BOOTSTRAP_UPDATES = 5  # Allow large corrections for the first few accepted measurements.
TRACK_STALE_SECONDS = 5.0  # Forget the estimate after five seconds without a measurement.
CAROUSEL_ACTIVE_CAP = 8  # Before an estimate exists, use at most eight roots, ordered by ID.
DEFAULT_SEPARATION_WEIGHT = 2.142  # Weights from Canopy iteration 60; kept as interface defaults.
DEFAULT_ALIGNMENT_WEIGHT = 1.213
DEFAULT_COHESION_WEIGHT = 0.493

AGENT_SIDE_M = 0.15
TRACKING_HEADING_GAIN = 1.0
LOCAL_HEADING_ALIGNMENT_GAIN = 0.5
LOCAL_HEADING_ALIGNMENT_EPSILON = AGENT_SIDE_M
SHORT_RANGE_SEPARATION_RADIUS_M = 1.5
SHORT_RANGE_SEPARATION_GAIN = 1.0
SHORT_RANGE_SEPARATION_POWER = 2.0
SEPARATION_TRACKING_RATIO = 0.1
TREE_HEADING_GAIN = 0.6
ROOT_HEADING_GAIN = 0.8
HEADING_TIME_CONSTANT_S = 0.20
HEAD_ON_ACTIVATION_DISTANCE_M = 3.0
HEAD_ON_AVOIDANCE_GAIN = 0.8
HEAD_ON_THRESHOLD = -0.7
PARCEL_DETERMINANT_EPSILON = 1e-9


@dataclass
class CarouselAgent(CanopyAgent):
    """A Canopy drone with extra fields for the shared target position, velocity, and current
    camera-duty holder.
    """

    track_position: Optional[Position] = None
    track_velocity: Position = (0.0, 0.0)
    track_seq: int = 0
    track_holder_id: Optional[int] = None
    track_miss_steps: int = 0
    track_update_count: int = 0
    track_state_step: Optional[int] = None
    track_first_handoff: bool = False

    def send_motion(self):
        packet = super().send_motion()
        packet["track_position"] = self.track_position
        packet["track_velocity"] = self.track_velocity
        packet["track_seq"] = self.track_seq
        packet["track_holder_id"] = self.track_holder_id
        packet["track_miss_steps"] = self.track_miss_steps
        packet["track_update_count"] = self.track_update_count
        packet["track_state_step"] = self.track_state_step
        packet["track_first_handoff"] = self.track_first_handoff
        return packet


def generate_carousel_agents(n_agents=20, world_size=500.0, seed=None, spawn_size=30.0):
    if seed is not None:
        random.seed(seed)

    spawn_size = min(max(spawn_size, 0.0), world_size)
    center = world_size / 2.0
    half = spawn_size / 2.0
    x_min = max(0.0, center - half)
    x_max = min(world_size, center + half)
    y_min = max(0.0, center - half)
    y_max = min(world_size, center + half)

    agents = []
    for agent_id in range(1, n_agents + 1):
        spawn_x = random.uniform(x_min, x_max)
        spawn_y = random.uniform(y_min, y_max)
        agent = CarouselAgent(agent_id=agent_id, position=(spawn_x, spawn_y))
        agents.append(agent)
    return agents


def _unit_heading(vector, fallback=None):
    magnitude = float(np.linalg.norm(vector))
    if magnitude >= 1e-12:
        return vector / magnitude
    if fallback is not None:
        fallback_magnitude = float(np.linalg.norm(fallback))
        if fallback_magnitude >= 1e-12:
            return fallback / fallback_magnitude
    return np.array((1.0, 0.0), dtype=float)


class _HeadingParcelTracker:
    """Maintain the shared target estimate and decide which root gets camera duty next."""

    def __init__(self):
        self.position = None
        self.velocity = np.zeros(2, dtype=float)
        self.holder_id = None
        self.update_count = 0
        self.miss_steps = 0
        self.sequence = 0
        self.first_handoff = True
        self.innovation = None
        self.gate_accepted = None

    @staticmethod
    def _observations(agents, bearings):
        observations = []
        for agent in agents:
            bearing = bearings.get(agent.agent_id)
            if not agent.active or bearing is None:
                continue
            camera_position = np.asarray(agent.position, dtype=float)
            bearing_direction = np.array((math.cos(bearing), math.sin(bearing)), dtype=float)
            observations.append((agent, camera_position, bearing_direction))
        return observations

    @staticmethod
    def triangulate(observations):
        if len(observations) < 2:
            return None

        normal_matrix = np.zeros((2, 2), dtype=float)
        right_hand_side = np.zeros(2, dtype=float)
        identity = np.eye(2, dtype=float)
        normalized_rays = []

        for origin, raw_direction in observations:
            direction = _unit_heading(raw_direction)
            # Each camera constrains the target across its line of sight, but not along it.
            projector = identity - np.outer(direction, direction)
            normal_matrix += projector
            right_hand_side += projector @ origin
            normalized_rays.append((origin, direction))

        # Reject nearly parallel viewing directions: small angle errors can give huge position
        # errors.
        eigenvalues = np.linalg.eigvalsh(normal_matrix)
        smallest_eigenvalue = eigenvalues[0]
        if smallest_eigenvalue <= 1e-8:
            return None

        condition_number = eigenvalues[-1] / smallest_eigenvalue
        if condition_number > 1e6:
            return None

        try:
            estimate = np.linalg.solve(normal_matrix, right_hand_side)
        except np.linalg.LinAlgError:
            return None

        if not np.all(np.isfinite(estimate)):
            return None

        # A valid estimate must be in front of every reporting camera.
        for origin, direction in normalized_rays:
            offset_from_camera = estimate - origin
            distance_along_ray = float(np.dot(offset_from_camera, direction))
            if distance_along_ray <= 0.0:
                return None

        return estimate

    @staticmethod
    def _clip(vector, maximum):
        magnitude = float(np.linalg.norm(vector))
        if magnitude <= maximum or magnitude < 1e-12:
            return vector
        return vector * (maximum / magnitude)

    def _next_holder(self, roots):
        if not roots:
            return None
        current = min(roots, key=lambda root: root.agent_id)
        for root in roots:
            if root.agent_id == self.holder_id:
                current = root
                break

        # Give the first handoff to a root with a different sideways viewpoint, then rotate by ID.
        if self.first_handoff:
            self.first_handoff = False
            return perpendicular_holder_id(roots, current.agent_id)

        root_ids = [root.agent_id for root in roots]
        return next_holder_id(root_ids, current.agent_id)

    def seed(self, agents, roots, bearings):
        observations = self._observations(agents, bearings)
        if not observations:
            return False

        reporter, origin, direction = min(
            observations,
            key=lambda observation: observation[0].agent_id)
        bearing_rays = [
            (ray_origin, ray_direction)
            for _, ray_origin, ray_direction in observations
        ]
        triangulated = self.triangulate(bearing_rays)
        # If the camera directions cannot be triangulated, start with a guessed distance.
        if triangulated is None:
            self.position = origin + SIGHT_LOOKAHEAD_M * direction
        else:
            self.position = triangulated

        self.velocity = np.zeros(2, dtype=float)
        self.holder_id = reporter.agent_id
        reporter_is_root = any(root.agent_id == self.holder_id for root in roots)
        if not reporter_is_root:
            first_root = min(roots, key=lambda root: root.agent_id)
            self.holder_id = first_root.agent_id

        self.update_count = 1
        self.miss_steps = 0
        self.sequence += 1
        self.first_handoff = True
        self.innovation = None
        self.gate_accepted = True
        return True

    def update(self, agents, roots, bearings, dt):
        if self.position is None:
            self.seed(agents, roots, bearings)
            return

        # Predict where the target should be using its last estimated velocity.
        predicted_position = self.position + dt * self.velocity
        observations = self._observations(agents, bearings)
        bearing_rays = [
            (origin, direction)
            for _, origin, direction in observations
        ]
        measurement = self.triangulate(bearing_rays)

        # If triangulation fails, project the prediction onto one camera's line of sight,
        # preferring the holder.
        if measurement is None and observations:
            fallback_observation = min(
                observations,
                key=lambda observation: observation[0].agent_id)
            for observation in observations:
                reporter, _, _ = observation
                if reporter.agent_id == self.holder_id:
                    fallback_observation = observation
                    break

            _, origin, direction = fallback_observation
            offset_from_camera = predicted_position - origin
            projection = float(np.dot(offset_from_camera, direction))
            distance_along_ray = max(projection, MIN_RAY_AHEAD_M)
            measurement = origin + distance_along_ray * direction

        self.innovation = None
        self.gate_accepted = None
        if measurement is None:
            self.position = predicted_position
            self.miss_steps += 1
        else:
            position_error = measurement - predicted_position
            self.innovation = float(np.linalg.norm(position_error))
            # Allow large early corrections, then reject measurements too far from the prediction.
            self.gate_accepted = (
                self.update_count < TRACK_BOOTSTRAP_UPDATES
                or self.innovation <= TRACK_INNOVATION_GATE_M
            )
            if self.gate_accepted:
                correction = TRACK_CORRECTION_GAIN * position_error
                corrected_position = predicted_position + correction
                # Estimate velocity from the corrected positions, but cap and smooth it to avoid
                # wild jumps.
                measured_velocity = (corrected_position - self.position) / dt
                observed_velocity = self._clip(measured_velocity, MAX_TRACK_SPEED_MPS)
                previous_velocity = (1.0 - TRACK_VELOCITY_GAIN) * self.velocity
                velocity_update = TRACK_VELOCITY_GAIN * observed_velocity
                self.velocity = self._clip(previous_velocity + velocity_update, MAX_TRACK_SPEED_MPS)
                self.position = corrected_position
                self.update_count += 1
                self.sequence += 1
            else:
                self.position = predicted_position
            # A rejected measurement still counts as a report, so it does not increase the miss
            # counter.
            self.miss_steps = 0

        time_without_report = self.miss_steps * dt
        if time_without_report >= TRACK_STALE_SECONDS:
            self.position = None
            self.velocity = np.zeros(2, dtype=float)
            self.holder_id = None
            self.update_count = 0
            self.first_handoff = True
            return
        self.holder_id = self._next_holder(roots)

    # Copy the shared parcel into each root's state for messaging and diagnostics.
    def sync_roots(self, roots, step):
        position = None
        if self.position is not None:
            position = tuple(float(component) for component in self.position)

        velocity = tuple(float(component) for component in self.velocity)
        for root in roots:
            root.track_position = position
            root.track_velocity = velocity
            root.track_seq = self.sequence
            root.track_holder_id = self.holder_id
            root.track_miss_steps = self.miss_steps
            root.track_update_count = self.update_count
            root.track_state_step = step
            root.track_first_handoff = self.first_handoff


def _parcel_turn_sign(agent, neighbor, parcel_position):
    agent_relative = np.asarray(agent.position, dtype=float) - parcel_position
    neighbor_relative = np.asarray(neighbor.position, dtype=float) - parcel_position
    determinant = float(
        agent_relative[0] * neighbor_relative[1]
        - agent_relative[1] * neighbor_relative[0])
    # Use the target-relative geometry to choose a turn direction; IDs break exact ties.
    if determinant > PARCEL_DETERMINANT_EPSILON:
        return 1.0
    if determinant < -PARCEL_DETERMINANT_EPSILON:
        return -1.0
    if agent.agent_id < neighbor.agent_id:
        return 1.0
    return -1.0


def initialize_carousel_cruise(agents, speed):
    initial_heading = None
    for agent in agents:
        velocity = np.asarray(agent.velocity, dtype=float)
        if float(np.linalg.norm(velocity)) >= 1e-12:
            initial_heading = _unit_heading(velocity)
            break
    if initial_heading is None:
        random_direction = np.random.uniform(-1.0, 1.0, size=2)
        initial_heading = _unit_heading(random_direction)

    for agent in agents:
        agent.max_speed = speed
        velocity = initial_heading * agent.max_speed
        agent.velocity = (float(velocity[0]), float(velocity[1]))


def compute_carousel_desired_headings(agents, pending_bearings, tracking_point_for):
    """A drone follows its own camera report when available, otherwise the shared target estimate.
    """
    agent_map = {agent.agent_id: agent for agent in agents}
    epsilon_squared = LOCAL_HEADING_ALIGNMENT_EPSILON ** 2
    desired_headings = {}

    for agent in agents:
        current_position = np.asarray(agent.position, dtype=float)
        current_velocity = np.asarray(agent.velocity, dtype=float)
        current_heading = _unit_heading(current_velocity)
        tracking_point = tracking_point_for(agent)
        reported_bearing = pending_bearings.get(agent.agent_id)

        if reported_bearing is not None:
            tracking_heading = np.array(
                (math.cos(reported_bearing), math.sin(reported_bearing)),
                dtype=float)
        elif tracking_point is not None:
            tracking_heading = _unit_heading(
                tracking_point - current_position,
                fallback=current_heading)
        else:
            tracking_heading = current_heading

        local_alignment = np.zeros(2, dtype=float)
        local_separation = np.zeros(2, dtype=float)
        local_separation_strength = 0.0
        local_head_on_avoidance = np.zeros(2, dtype=float)
        separation_active = False

        for connection in agent.connections:
            neighbor_id = int(connection["agent_id"])
            neighbor = agent_map.get(neighbor_id)
            if neighbor is None:
                continue

            neighbor_position = np.asarray(neighbor.position, dtype=float)
            neighbor_velocity = np.asarray(neighbor.velocity, dtype=float)
            neighbor_heading = _unit_heading(neighbor_velocity)
            displacement = neighbor_position - current_position
            distance_squared = float(np.dot(displacement, displacement))
            distance = math.sqrt(distance_squared)

            # Closer neighbors have more influence on heading alignment, with a minimum denominator.
            heading_difference = neighbor_heading - current_heading
            alignment_denominator = max(distance_squared, epsilon_squared)
            local_alignment += heading_difference / alignment_denominator

            if distance < SHORT_RANGE_SEPARATION_RADIUS_M:
                separation_active = True
                if distance > 1e-12:
                    away_from_neighbor = -displacement
                else:
                    # If drones overlap exactly, use their IDs to make them move apart in
                    # opposite directions.
                    offset_x = -AGENT_SIDE_M
                    if agent.agent_id > neighbor.agent_id:
                        offset_x = AGENT_SIDE_M
                    away_from_neighbor = np.array((offset_x, 0.0), dtype=float)

                separation_margin = SHORT_RANGE_SEPARATION_RADIUS_M - distance
                proximity_fraction = separation_margin / SHORT_RANGE_SEPARATION_RADIUS_M
                proximity = proximity_fraction ** SHORT_RANGE_SEPARATION_POWER
                separation_denominator = max(distance, AGENT_SIDE_M) ** 3
                local_separation += proximity * away_from_neighbor / separation_denominator
                local_separation_strength += proximity

            # Only add a head-on avoidance turn if nearby drones are facing each other and
            # closing in.
            heading_dot_product = float(np.dot(current_heading, neighbor_heading))
            headings_opposed = heading_dot_product < HEAD_ON_THRESHOLD
            closing = float(np.dot(heading_difference, displacement)) < 0.0
            if (
                tracking_point is not None
                and distance < HEAD_ON_ACTIVATION_DISTANCE_M
                and headings_opposed
                and closing
            ):
                turn_sign = _parcel_turn_sign(agent, neighbor, tracking_point)
                perpendicular_heading = np.array(
                    (-current_heading[1], current_heading[0]),
                    dtype=float)
                local_head_on_avoidance += turn_sign * perpendicular_heading

        # Roots match other roots' headings; ordinary members also follow their own root.
        coupling = np.zeros(2, dtype=float)
        if agent.root_status and agent.received_root_motion:
            peer_headings = []
            for packet in agent.received_root_motion:
                peer_velocity = np.asarray(packet["velocity"], dtype=float)
                peer_headings.append(_unit_heading(peer_velocity))

            average_heading = np.mean(peer_headings, axis=0)
            coupling += ROOT_HEADING_GAIN * (average_heading - current_heading)
        elif not agent.root_status and agent.tree_alignment is not None:
            own_root = agent_map.get(agent.tree_alignment)
            if own_root is not None:
                root_velocity = np.asarray(own_root.velocity, dtype=float)
                root_heading = _unit_heading(root_velocity)
                coupling += TREE_HEADING_GAIN * (root_heading - current_heading)

        # Reduce the pull toward the target when a nearby drone needs more separation.
        tracking_weight = TRACKING_HEADING_GAIN
        if separation_active:
            tracking_weight = (
                SEPARATION_TRACKING_RATIO
                * SHORT_RANGE_SEPARATION_GAIN
                * local_separation_strength
            )
        tracking_term = tracking_weight * tracking_heading
        alignment_term = LOCAL_HEADING_ALIGNMENT_GAIN * local_alignment
        separation_term = SHORT_RANGE_SEPARATION_GAIN * local_separation
        head_on_term = HEAD_ON_AVOIDANCE_GAIN * local_head_on_avoidance
        desired_vector = (
            tracking_term
            + alignment_term
            + coupling
            + separation_term
            + head_on_term
        )

        fallback = tracking_heading
        if separation_active:
            fallback = current_heading

        desired_headings[agent.agent_id] = _unit_heading(desired_vector, fallback=fallback)
    return desired_headings


def integrate_carousel_headings(agents, desired_headings, dt, world_size):
    """Turn gradually instead of snapping to the desired heading, and reverse direction when
    reaching a wall.
    """
    # The time constant controls how quickly a drone turns toward a new desired heading.
    heading_response = 1.0 - math.exp(-dt / HEADING_TIME_CONSTANT_S)
    lower_bound = AGENT_SIDE_M / 2.0
    upper_bound = world_size - lower_bound

    for agent in agents:
        current_velocity = np.asarray(agent.velocity, dtype=float)
        current_heading = _unit_heading(current_velocity)
        desired_heading = desired_headings[agent.agent_id]
        blended_heading = (
            (1.0 - heading_response) * current_heading
            + heading_response * desired_heading
        )
        heading = _unit_heading(blended_heading, fallback=current_heading)

        current_position = np.asarray(agent.position, dtype=float)
        position = current_position + heading * agent.max_speed * dt
        outside_bounds = (position < lower_bound) | (position > upper_bound)
        # Reverse the entire heading at a wall, not just the component perpendicular to it.
        if np.any(outside_bounds):
            position = np.clip(position, lower_bound, upper_bound)
            heading = -heading

        velocity = heading * agent.max_speed
        agent.position = (float(position[0]), float(position[1]))
        agent.velocity = (float(velocity[0]), float(velocity[1]))


def project_guess_onto_ray(guess, origin, bearing):
    """A camera only tells us a direction, so move the old estimate onto that line of sight or
    start with a 120 m guess.
    """
    direction_x = math.cos(bearing)
    direction_y = math.sin(bearing)

    if guess is None:
        distance_along_ray = SIGHT_LOOKAHEAD_M
    else:
        offset_x = guess[0] - origin[0]
        offset_y = guess[1] - origin[1]
        projection = offset_x * direction_x + offset_y * direction_y
        distance_along_ray = max(projection, MIN_RAY_AHEAD_M)

    return (
        origin[0] + distance_along_ray * direction_x,
        origin[1] + distance_along_ray * direction_y,
    )


def next_holder_id(root_ids, current):
    ordered_root_ids = sorted(root_ids)
    if not ordered_root_ids:
        raise ValueError("next_holder_id requires at least one root")
    if current is None or current not in ordered_root_ids:
        return ordered_root_ids[0]

    current_index = ordered_root_ids.index(current)
    next_index = (current_index + 1) % len(ordered_root_ids)
    return ordered_root_ids[next_index]


def ingest_track_from_peers(agent):
    best_seq = agent.track_seq
    best_pos = agent.track_position
    best_velocity = agent.track_velocity
    best_holder = agent.track_holder_id
    best_misses = agent.track_miss_steps
    best_updates = agent.track_update_count
    for packet in agent.received_root_motion:
        seq_raw = packet.get("track_seq")
        if seq_raw is None:
            continue
        seq = int(seq_raw)
        if seq < best_seq:
            continue
        pos = packet.get("track_position")
        velocity = packet.get("track_velocity", (0.0, 0.0))
        holder = packet.get("track_holder_id")
        parsed_pos = None
        if pos is not None:
            parsed_pos = (float(pos[0]), float(pos[1]))
        parsed_holder = None
        if holder is not None:
            parsed_holder = int(holder)

        # For equally recent messages, prefer one that contains a position.
        newer_sequence = seq > best_seq
        fills_missing_position = (
            seq == best_seq and parsed_pos is not None and best_pos is None
        )
        if not (newer_sequence or fills_missing_position):
            continue

        best_seq = seq
        best_pos = parsed_pos
        best_velocity = (float(velocity[0]), float(velocity[1]))
        best_holder = parsed_holder
        best_misses = int(packet.get("track_miss_steps", 0))
        best_updates = int(packet.get("track_update_count", 0))
        agent.track_state_step = packet.get("track_state_step")
        agent.track_first_handoff = bool(packet.get("track_first_handoff", False))

    agent.track_seq = best_seq
    agent.track_position = best_pos
    agent.track_velocity = best_velocity
    agent.track_holder_id = best_holder
    agent.track_miss_steps = best_misses
    agent.track_update_count = best_updates


def _cross_track_rank(origin, candidate):
    """Measure how far to the side a candidate is from the origin drone's direction of travel.
    Lower IDs win ties.
    """
    velocity = np.array(origin.velocity, dtype=float)
    speed = float(np.linalg.norm(velocity))
    direction = None
    if speed > 1e-9:
        direction = velocity / speed

    candidate_position = np.array(candidate.position, dtype=float)
    origin_position = np.array(origin.position, dtype=float)
    offset = candidate_position - origin_position
    if direction is None:
        separation = float(np.linalg.norm(offset))
    else:
        cross_product = direction[0] * offset[1] - direction[1] * offset[0]
        separation = float(abs(cross_product))

    return separation, -candidate.agent_id


def perpendicular_holder_id(roots, current_id):
    """Choose the root farthest to the side of the current root's flight path."""
    if not roots:
        raise ValueError("perpendicular_holder_id requires at least one root")
    current = roots[0]
    for root in roots:
        if root.agent_id == current_id:
            current = root
            break

    candidates = [
        root for root in roots if root.agent_id != current.agent_id
    ]
    if not candidates:
        return current.agent_id
    next_holder = max(candidates, key=lambda root: _cross_track_rank(current, root))
    return next_holder.agent_id


def perpendicular_tree_member_id(agents, root_id):
    """Choose a reachable group member farthest to the side of its root's flight path."""
    root = None
    for agent in agents:
        if agent.root_status and agent.agent_id == root_id:
            root = agent
            break

    if root is None:
        return None
    reachable_members = []
    for agent in agents:
        if agent.root_status or agent.tree_alignment != root_id:
            continue
        if agent.physically_reachable:
            reachable_members.append(agent)

    if not reachable_members:
        return None

    selected_member = max(reachable_members, key=lambda member: _cross_track_rank(root, member))
    return selected_member.agent_id


def scorer_pair_stats(bearings):
    """Count usable bearing pairs and measure how far their viewing directions are from being
    parallel.
    """
    hits = _intersection_points(bearings)
    if not hits:
        return 0, None
    crosses = []
    for _point, i, j in hits:
        _origin1, bearing1 = bearings[i]
        _origin2, bearing2 = bearings[j]
        crosses.append(
            abs(
                math.cos(bearing1) * math.sin(bearing2)
                - math.sin(bearing1) * math.cos(bearing2)))
    return len(hits), float(sum(crosses) / len(crosses))


def simulate_carousel_motion(
    agents,
    world_size,
    n_steps,
    dt,
    target,
    separation_weight=DEFAULT_SEPARATION_WEIGHT,
    alignment_weight=DEFAULT_ALIGNMENT_WEIGHT,
    cohesion_weight=DEFAULT_COHESION_WEIGHT,
    speed=AGENT_SPEED,
    query_radius=QUERY_RADIUS,
    query_radius_max=R_MAX,
    active_cap=CAROUSEL_ACTIVE_CAP,
    on_lock=None,
    on_sense=None,
    on_step_log=None,
    root_channel=None):
    """Build the tree network once and rotate sensing duty while the drones follow a shared target
    estimate.
    """
    if active_cap < 1:
        raise ValueError("Carousel active_cap must be at least 1")
    if dt <= 0.0:
        raise ValueError("Carousel dt must be positive")

    # These arguments keep the interface compatible with the experiment runner.
    # Carousel uses its own heading gains rather than these flocking weights.
    _ = (separation_weight, alignment_weight, cohesion_weight)

    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        build_local_connections(agents, r=query_radius, r_max=query_radius_max, r_step=2.0)

    roots = [agent for agent in agents if agent.root_status]
    roots.sort(key=lambda agent: agent.agent_id)
    if not roots:
        raise ValueError("Carousel requires at least one elected root")

    initialize_carousel_cruise(agents, speed)

    transport = None
    if root_channel is not None:
        from carousel_channel import CarouselRootTransport

        transport = CarouselRootTransport(root_channel, agents)

    tracker = _HeadingParcelTracker()
    root_lock_tracker = _RootBearingLockTracker()
    pending_bearings = {}
    last_lock = None
    last_source = None
    selected_member_id = None

    def apply_sensor_activity():
        nonlocal selected_member_id
        selected_member_id = None
        # Before tracking, search with a capped set of roots. Once a parcel exists, use the
        # holder and one sideways member if available.
        if tracker.position is None or tracker.holder_id is None:
            active_ids = {root.agent_id for root in roots[:active_cap]}
        else:
            active_ids = {tracker.holder_id}
            selected_member_id = perpendicular_tree_member_id(agents, tracker.holder_id)
            if selected_member_id is not None:
                active_ids.add(selected_member_id)
        for agent in agents:
            agent.active = agent.agent_id in active_ids

    def emit_lock(step, fix, source):
        nonlocal last_lock, last_source
        fresh_fix = fix is not None and source is not None
        if fresh_fix:
            last_lock = fix
            last_source = source

        if on_lock is None:
            return

        if fresh_fix:
            reported_position = fix
            reported_source = source
        elif last_lock is not None and last_source is not None:
            reported_position = last_lock
            reported_source = LOCK_SOURCE_HELD_PREFIX + last_source
        else:
            reported_position = None
            reported_source = LOCK_SOURCE_NONE

        observation = LockObservation(
            step=step,
            position=reported_position,
            source=reported_source,
            fresh=fresh_fix,
            target_position=target.position)
        on_lock(observation)

    def emit_step_log(step, bearings, source):
        if on_step_log is None:
            return

        pair_count, mean_cross = scorer_pair_stats(bearings)
        active_ids = sorted(agent.agent_id for agent in agents if agent.active)

        parcel_x = None
        parcel_y = None
        parcel_speed = None
        parcel_error = None
        track_sequence = None
        if tracker.position is not None:
            parcel_x = tracker.position[0]
            parcel_y = tracker.position[1]
            parcel_speed = float(np.linalg.norm(tracker.velocity))
            parcel_error = math.hypot(parcel_x - target.position[0], parcel_y - target.position[1])
            track_sequence = tracker.sequence

        cross_track_score = None
        if selected_member_id is not None and tracker.holder_id is not None:
            holder = next((agent for agent in agents if agent.agent_id == tracker.holder_id), None)
            selected = next(
                (agent for agent in agents if agent.agent_id == selected_member_id),
                None)
            if holder is not None and selected is not None:
                cross_track_score = _cross_track_rank(holder, selected)[0]

        log_row = {
            "parcel_x": parcel_x,
            "parcel_y": parcel_y,
            "parcel_speed": parcel_speed,
            "holder_id": tracker.holder_id,
            "track_seq": track_sequence,
            "track_miss_steps": tracker.miss_steps,
            "track_update_count": tracker.update_count,
            "innovation_m": tracker.innovation,
            "gate_accepted": tracker.gate_accepted,
            "selected_member_id": selected_member_id,
            "cross_track_score": cross_track_score,
            "n_active": len(active_ids),
            "active_ids": ";".join(str(agent_id) for agent_id in active_ids),
            "scorer_n_pairs": pair_count,
            "scorer_mean_abs_cross": mean_cross,
            "scorer_source": source,
            "parcel_error": parcel_error,
            "root_parcel_errors_m": "",
        }

        if transport is not None:
            root_parcel_errors = []
            for root in roots:
                if root.track_position is None:
                    continue
                error = math.hypot(
                    root.track_position[0] - target.position[0],
                    root.track_position[1] - target.position[1])
                root_parcel_errors.append(str(error))

            log_row["root_parcel_errors_m"] = ";".join(root_parcel_errors)
            log_row.update(transport.diagnostics(step))

        on_step_log(step, log_row)

    def sense_and_emit(step):
        nonlocal pending_bearings
        # The scoring triangulation is separate from the parcel estimate used to steer.
        bearings, details = collect_swarm_bearings(agents, target, world_size)
        bearing_sources = _bearing_sources(details)
        fix, source = _triangulate_classified(bearings, bearing_sources)
        emit_lock(step, fix, source)

        pending_bearings = {
            detail.agent_id: detail.reported_bearing
            for detail in details
        }
        locked_roots = root_lock_tracker.update(agents, details)
        if on_sense is not None:
            on_sense(step, agents, details, locked_roots, target, root_lock_tracker)

        # Update the shared estimate, then choose which cameras will be on for the next reading.
        tracker.update(agents, roots, pending_bearings, dt)
        tracker.sync_roots(roots, step)
        apply_sensor_activity()
        emit_step_log(step, bearings, source)

    apply_sensor_activity()
    sense_and_emit(0)

    for step in range(1, n_steps + 1):
        if transport is None:
            exchange_root_motion(agents)
        else:
            transport.exchange(step)
            # The optional channel changes received motion packets; the controller still shares
            # its central tracker state.
            tracker.sync_roots(roots, step)

        desired_headings = compute_carousel_desired_headings(
            agents,
            pending_bearings,
            lambda _agent, _tracker=tracker: _tracker.position)
        integrate_carousel_headings(agents, desired_headings, dt, world_size)
        target.step(dt, world_size)
        sense_and_emit(step)


def self_check_carousel_track():
    origin = (0.0, 0.0)
    seeded = project_guess_onto_ray(None, origin, 0.0)
    assert abs(seeded[0] - SIGHT_LOOKAHEAD_M) < 1e-6
    assert abs(seeded[1]) < 1e-6
    slid = project_guess_onto_ray((10.0, 10.0), origin, 0.0)
    assert abs(slid[0] - 10.0) < 1e-6
    assert abs(slid[1]) < 1e-6

    assert next_holder_id([7, 1, 3], 3) == 7
    assert next_holder_id([7, 1, 3], 7) == 1
    assert next_holder_id([7, 1, 3], None) == 1

    a = CarouselAgent(agent_id=1, position=(0.0, 0.0), root_status=True, tree_alignment=1)
    b = CarouselAgent(agent_id=3, position=(0.0, 10.0), root_status=True, tree_alignment=3)
    a.track_position = (50.0, 0.0)
    a.track_seq = 4
    a.track_holder_id = 3
    packet = a.send_motion()
    b.receive_root_motion(packet)
    ingest_track_from_peers(b)
    assert b.track_seq == 4
    assert b.track_position is not None
    assert abs(b.track_position[0] - 50.0) < 1e-6

    a.velocity = (1.0, 0.0)
    assert perpendicular_holder_id([a, b], a.agent_id) == b.agent_id

    capped_agents = [
        CarouselAgent(
            agent_id=agent_id,
            position=(0.0, 0.0),
            root_status=True,
            tree_alignment=agent_id)
        for agent_id in range(1, 11)
    ]
    capped_agents.extend(
        (
            CarouselAgent(agent_id=11, position=(10.0, 1.0), root_status=False, tree_alignment=3),
            CarouselAgent(agent_id=12, position=(0.0, 10.0), root_status=False, tree_alignment=3),
        ))
    capped_agents[2].velocity = (1.0, 0.0)
    assert perpendicular_tree_member_id(capped_agents, 3) == 12

    tracker = _HeadingParcelTracker()
    reporter = CarouselAgent(agent_id=1, position=(0.0, 0.0), root_status=True)
    reporter.active = True
    assert tracker.seed([reporter], [reporter], {1: 0.0})
    assert tracker.position is not None
    assert tracker.holder_id == 1
    tracker.sequence = 100
    tracker.position = None
    tracker.seed([reporter], [reporter], {1: 0.0})
    assert tracker.sequence == 101

    n_pairs, mean_cross = scorer_pair_stats([((0.0, 0.0), 0.0), ((10.0, 10.0), -math.pi / 2.0)])
    assert n_pairs == 1
    assert mean_cross is not None and mean_cross > 0.0


if __name__ == "__main__":
    self_check_carousel_track()
    print("Carousel track self-check OK")
