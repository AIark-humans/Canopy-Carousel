"""Runs the Olfati-Saber baseline and provides shared camera and triangulation functions for the
other controllers.
"""

import csv
import itertools
import math
import random
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

from agent import AGENT_SPEED, Agent, OlfatiSaberParams, VirtualLeader
from target import Target, spawn_target

Position = Tuple[float, float]

# Reserve ID 0 for the imaginary leader; actual drones start at 1.
LEADER_AGENT_ID = 0


def generate_agents(n_agents=20, world_size=500.0, seed=None, spawn_size=30.0):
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
        agent = Agent(agent_id=agent_id, position=(spawn_x, spawn_y))
        agents.append(agent)
    return agents


def swarm_centroid(agents):
    if not agents:
        raise ValueError("swarm_centroid requires at least one agent")
    agent_count = float(len(agents))
    position_sum_x = sum(agent.position[0] for agent in agents)
    position_sum_y = sum(agent.position[1] for agent in agents)
    return (position_sum_x / agent_count, position_sum_y / agent_count)


def virtual_leader_at_swarm(agents):
    """The imaginary leader starts at the middle of the swarm before any target sightings."""
    return VirtualLeader(position=swarm_centroid(agents), velocity=(0.0, 0.0))


def update_connectivity(agents, r):
    for agent in agents:
        agent.update_connectivity(agents, r=r)


def _reflect_at_walls(position, velocity, world_size):
    x, y = position
    vx, vy = velocity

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

    return (x, y), (vx, vy)


# Nearly parallel viewing directions give unreliable intersections (about 0.06 degrees or less).
MIN_BEARING_SEPARATION = 1e-3


@dataclass
class AgentDetection:
    """Records both what the simulated camera reports and whether the report was actually correct.
    """

    agent_id: int
    in_fov: bool
    detection_prob: float
    true_detected: bool
    false_positive: bool
    reported_bearing: Optional[float]  # Radians; None means the camera reported nothing.


Bearing = Tuple[Position, float]

LOCK_SOURCE_ACTUAL = "actual_detection"
LOCK_SOURCE_FALSE = "false_detection"
LOCK_SOURCE_MIXED = "mixed_detection"
LOCK_SOURCE_NONE = "none"
LOCK_SOURCE_HELD_PREFIX = "held_"


@dataclass
class LockObservation:
    """The scored target estimate can be new, held from an earlier step, or missing. The source
    label distinguishes real detections from false or mixed reports.
    """

    step: int
    position: Optional[Position]
    source: str
    fresh: bool
    target_position: Position


def collect_swarm_bearings(agents, target, world_size):
    """Simulate camera readings, including missed detections, noisy directions, and false alarms.
    Return both the reported directions and the details used for scoring.
    """
    bearings = []
    details = []

    for agent in agents:
        in_fov = agent.can_see(target.position)
        detection_probability = 0.0
        true_detected = False

        if in_fov:
            distance = agent.distance_to(target.position)
            detection_probability = agent.detection_probability(distance, target_dc=target.dc)
            true_detected = random.random() < detection_probability

        # A false alarm can still occur even when the real target is outside the camera view.
        false_positive = agent.roll_false_positive()

        if true_detected:
            # If both a true detection and false alarm occur, use the true detection.
            bearing_noise_std = math.radians(float(getattr(agent, "bearing_noise_std_deg", 0.0)))
            true_bearing = agent.bearing_to(target.position)
            bearing_error = random.gauss(0.0, bearing_noise_std)
            reported_bearing = true_bearing + bearing_error
        elif false_positive:
            reported_bearing = agent.random_bearing_in_view()
        else:
            reported_bearing = None

        if reported_bearing is not None:
            bearings.append((agent.position, reported_bearing))

        details.append(
            AgentDetection(
                agent_id=agent.agent_id,
                in_fov=in_fov,
                detection_prob=detection_probability,
                true_detected=true_detected,
                false_positive=false_positive,
                reported_bearing=reported_bearing))

    return bearings, details


def _bearing_intersection(a, b):
    """Only accept intersections in front of both cameras, and reject nearly parallel lines of
    sight.
    """
    first_origin, first_bearing = a
    second_origin, second_bearing = b

    first_direction_x = math.cos(first_bearing)
    first_direction_y = math.sin(first_bearing)
    second_direction_x = math.cos(second_bearing)
    second_direction_y = math.sin(second_bearing)

    # The cross product tells us whether the two viewing directions are nearly parallel.
    determinant = (
        first_direction_x * second_direction_y
        - first_direction_y * second_direction_x
    )
    if abs(determinant) < MIN_BEARING_SEPARATION:
        return None

    origin_offset_x = second_origin[0] - first_origin[0]
    origin_offset_y = second_origin[1] - first_origin[1]

    first_ray_distance = (
        origin_offset_x * second_direction_y - origin_offset_y * second_direction_x
    ) / determinant
    second_ray_distance = (
        origin_offset_x * first_direction_y - origin_offset_y * first_direction_x
    ) / determinant

    # Negative distances would put the intersection behind a camera.
    if first_ray_distance <= 0.0 or second_ray_distance <= 0.0:
        return None

    intersection_x = first_origin[0] + first_ray_distance * first_direction_x
    intersection_y = first_origin[1] + first_ray_distance * first_direction_y
    return (intersection_x, intersection_y)


def _bearing_sources(details):
    sources = []
    for detail in details:
        if detail.reported_bearing is None:
            continue
        if detail.true_detected:
            sources.append(LOCK_SOURCE_ACTUAL)
        else:
            sources.append(LOCK_SOURCE_FALSE)
    return sources


def _intersection_points(bearings):
    hits = []
    if len(bearings) < 2:
        return hits
    bearing_indices = range(len(bearings))
    for first_index, second_index in itertools.combinations(bearing_indices, 2):
        point = _bearing_intersection(bearings[first_index], bearings[second_index])
        if point is not None:
            hits.append((point, first_index, second_index))
    return hits


def _classify_contributing_sources(hits, sources):
    """Classify only the bearings that contributed to a usable intersection, not every camera
    report.
    """
    contributing_sources = set()
    for _point, first_index, second_index in hits:
        contributing_sources.add(sources[first_index])
        contributing_sources.add(sources[second_index])

    if contributing_sources == {LOCK_SOURCE_ACTUAL}:
        return LOCK_SOURCE_ACTUAL
    if contributing_sources == {LOCK_SOURCE_FALSE}:
        return LOCK_SOURCE_FALSE
    return LOCK_SOURCE_MIXED


def _triangulate_classified(bearings, sources=None):
    """Average the usable pairwise intersections and record whether they came from real or false
    sightings.
    """
    hits = _intersection_points(bearings)
    if not hits:
        return None, None

    intersection_count = len(hits)
    sum_x = sum(point[0] for point, _i, _j in hits)
    sum_y = sum(point[1] for point, _i, _j in hits)
    position = (sum_x / intersection_count, sum_y / intersection_count)

    if sources is None:
        return position, None
    lock_source = _classify_contributing_sources(hits, sources)
    return position, lock_source


def _snapshot_positions(agents, leader, target, step, dt, detection_by_id):
    elapsed_time = step * dt
    records = []
    for agent in agents:
        record = {
            "step": step,
            "time": elapsed_time,
            "agent_id": agent.agent_id,
            "x": agent.position[0],
            "y": agent.position[1],
            "kind": "agent",
            "width": "",
            "height": "",
            "in_fov": "",
            "detection_prob": "",
            "true_detected": "",
            "false_positive": "",
            "reported_bearing_deg": "",
        }
        detection = detection_by_id.get(agent.agent_id)
        if detection:
            record["in_fov"] = int(detection.in_fov)
            record["detection_prob"] = detection.detection_prob
            record["true_detected"] = int(detection.true_detected)
            record["false_positive"] = int(detection.false_positive)
            if detection.reported_bearing is not None:
                record["reported_bearing_deg"] = math.degrees(detection.reported_bearing)
        records.append(record)

    records.append(
        {
            "step": step,
            "time": elapsed_time,
            "agent_id": LEADER_AGENT_ID,
            "x": leader.position[0],
            "y": leader.position[1],
            "kind": "leader",
            "width": "",
            "height": "",
            "in_fov": "",
            "detection_prob": "",
            "true_detected": "",
            "false_positive": "",
            "reported_bearing_deg": "",
        })

    records.append(
        {
            "step": step,
            "time": elapsed_time,
            "agent_id": "",
            "x": target.position[0],
            "y": target.position[1],
            "kind": "target",
            "width": target.width,
            "height": target.height,
            "in_fov": "",
            "detection_prob": "",
            "true_detected": "",
            "false_positive": "",
            "reported_bearing_deg": "",
        })
    return records


def save_position_csv(path, records, world_size):
    fieldnames = [
        "step",
        "time",
        "agent_id",
        "x",
        "y",
        "world_size",
        "kind",
        "width",
        "height",
        "in_fov",
        "detection_prob",
        "true_detected",
        "false_positive",
        "reported_bearing_deg",
    ]
    with open(path, "w", newline="", encoding="utf-8") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
        writer.writeheader()
        for record in records:
            row = {**record, "world_size": world_size}
            writer.writerow(row)


def simulate_alpha_gamma_motion(
    agents,
    leader,
    params,
    world_size,
    n_steps,
    dt,
    agent_max_speed=AGENT_SPEED,
    target=None,
    verbose=True,
    record_trajectory=True,
    on_state=None,
    on_lock=None):
    """Take camera readings at the start and after each movement step. The shared leader follows
    the last usable triangulated position.
    """
    if target is None:
        target = spawn_target(world_size=world_size, drone_max_speed=agent_max_speed)

    for agent in agents:
        agent.max_speed = agent_max_speed
        # Give stationary drones a direction so their forward-facing cameras can work.
        if agent.velocity == (0.0, 0.0):
            direction = np.random.uniform(-1.0, 1.0, size=2)
            norm = np.linalg.norm(direction)
            if norm > 1e-9:
                unit = direction / norm * agent_max_speed
                agent.velocity = (float(unit[0]), float(unit[1]))

    update_connectivity(agents, r=params.r)

    # The initial swarm center is only a starting waypoint, not a target detection.
    # On a miss, the leader stays at the last usable intersection indefinitely.
    last_lock = None
    last_source = None

    def _apply_fix(fix, source):
        nonlocal last_lock, last_source
        if fix is not None:
            leader.position = fix
            last_lock = fix
            last_source = source
        leader.velocity = (0.0, 0.0)

    def _emit_lock_from(step, fix, source):
        if on_lock is None:
            return

        fresh_fix = fix is not None and source is not None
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

    initial_bearings, initial_detections = collect_swarm_bearings(agents, target, world_size)
    initial_sources = _bearing_sources(initial_detections)
    initial_fix, initial_source = _triangulate_classified(initial_bearings, initial_sources)
    _apply_fix(initial_fix, initial_source)
    initial_detection_by_id = {
        detection.agent_id: detection
        for detection in initial_detections
    }

    trajectory = []
    if record_trajectory:
        trajectory = _snapshot_positions(
            agents,
            leader,
            target,
            step=0,
            dt=dt,
            detection_by_id=initial_detection_by_id)

    _emit_lock_from(0, initial_fix, initial_source)
    if on_state is not None:
        on_state(0, agents, target, leader)

    fix_steps = 0
    if initial_fix is not None:
        fix_steps = 1

    for step in range(1, n_steps + 1):
        update_connectivity(agents, r=params.r)

        # Calculate all steering commands before moving any drone so updates are simultaneous.
        controls = []
        for agent in agents:
            control = agent.compute_control(agents, leader, params)
            controls.append(control)

        for agent, control in zip(agents, controls):
            agent.step(control, dt, max_speed=agent_max_speed)
            agent.position, agent.velocity = _reflect_at_walls(
                agent.position,
                agent.velocity,
                world_size)

        target.step(dt, world_size)

        bearings, details = collect_swarm_bearings(agents, target, world_size)
        bearing_sources = _bearing_sources(details)
        fix, source = _triangulate_classified(bearings, bearing_sources)
        if fix is not None:
            fix_steps += 1
        _apply_fix(fix, source)
        detection_by_id = {detail.agent_id: detail for detail in details}

        if record_trajectory:
            step_records = _snapshot_positions(
                agents,
                leader,
                target,
                step=step,
                dt=dt,
                detection_by_id=detection_by_id)
            trajectory.extend(step_records)

        _emit_lock_from(step, fix, source)
        if on_state is not None:
            on_state(step, agents, target, leader)

    if verbose:
        print(
            "Leader position updated by a fresh triangulation fix "
            f"on {fix_steps}/{n_steps + 1} steps.")
    return trajectory
