"""Reynolds flocking without Canopy's tree structure. Triangulation measures performance but does
not steer the swarm.
"""

import numpy as np

from agent import AGENT_SPEED, Agent, OlfatiSaberParams
from simulation import (
    LOCK_SOURCE_HELD_PREFIX,
    LOCK_SOURCE_NONE,
    LockObservation,
    _bearing_sources,
    _reflect_at_walls,
    _triangulate_classified,
    collect_swarm_bearings,
    update_connectivity,
)
from target import Target, spawn_target


Position = tuple[float, float]

# Use Canopy's tuned weights so the comparison isolates the effect of the tree and tracking rules.
DEFAULT_SEPARATION_WEIGHT = 2.142
DEFAULT_ALIGNMENT_WEIGHT = 1.213
DEFAULT_COHESION_WEIGHT = 0.493


def reynolds_control(agent, agents, separation_weight, alignment_weight, cohesion_weight):
    """Combine separation, velocity matching, and attraction toward neighbors. Isolated drones make
    small random turns.
    """
    agent_map = {other.agent_id: other for other in agents}
    neighbors = []
    for connection in agent.connections:
        neighbor_id = int(connection["agent_id"])
        neighbor = agent_map.get(neighbor_id)
        if neighbor is not None:
            neighbors.append(neighbor)

    if not neighbors:
        jitter = np.random.uniform(-0.3, 0.3, size=2)
        return (float(jitter[0]), float(jitter[1]))

    current_position = np.array(agent.position, dtype=float)
    current_velocity = np.array(agent.velocity, dtype=float)
    separation = np.zeros(2, dtype=float)
    cohesion_sum = np.zeros(2, dtype=float)
    alignment_sum = np.zeros(2, dtype=float)

    for neighbor in neighbors:
        neighbor_position = np.array(neighbor.position, dtype=float)
        neighbor_velocity = np.array(neighbor.velocity, dtype=float)
        offset = current_position - neighbor_position
        distance = float(np.linalg.norm(offset))
        if distance > 1e-9:
            # The push away from a neighbor grows as the distance between drones shrinks.
            distance_squared = distance * distance
            separation += offset / distance_squared

        cohesion_sum += neighbor_position
        alignment_sum += neighbor_velocity

    neighbor_count = len(neighbors)
    average_position = cohesion_sum / neighbor_count
    average_velocity = alignment_sum / neighbor_count
    separation_term = separation_weight * separation
    alignment_term = alignment_weight * (average_velocity - current_velocity)
    cohesion_term = cohesion_weight * (average_position - current_position)
    steering = separation_term + alignment_term + cohesion_term
    return (float(steering[0]), float(steering[1]))


def simulate_reynolds_motion(
    agents,
    world_size,
    n_steps,
    dt,
    target,
    separation_weight=DEFAULT_SEPARATION_WEIGHT,
    alignment_weight=DEFAULT_ALIGNMENT_WEIGHT,
    cohesion_weight=DEFAULT_COHESION_WEIGHT,
    neighbor_r=None,
    agent_max_speed=AGENT_SPEED,
    on_lock=None):
    """Take camera readings at the start, then after every movement step."""
    if target is None:
        target = spawn_target(world_size=world_size, drone_max_speed=agent_max_speed)
    if neighbor_r is None:
        neighbor_r = OlfatiSaberParams().r

    for agent in agents:
        agent.max_speed = agent_max_speed
        if agent.velocity == (0.0, 0.0):
            direction = np.random.uniform(-1.0, 1.0, size=2)
            norm = float(np.linalg.norm(direction))
            if norm > 1e-9:
                unit = direction / norm * agent_max_speed
                agent.velocity = (float(unit[0]), float(unit[1]))

    last_lock = None
    last_source = None

    def _emit_lock_from(step, fix, source):
        nonlocal last_lock, last_source
        if on_lock is None:
            return

        # Keep the last estimate for reporting, but label it as held so it is not scored as a
        # new detection.
        fresh_fix = fix is not None and source is not None
        if fresh_fix:
            last_lock = fix
            last_source = source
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

    update_connectivity(agents, r=neighbor_r)
    initial_bearings, initial_detections = collect_swarm_bearings(agents, target, world_size)
    initial_sources = _bearing_sources(initial_detections)
    initial_fix, initial_source = _triangulate_classified(initial_bearings, initial_sources)
    _emit_lock_from(0, initial_fix, initial_source)

    for step in range(1, n_steps + 1):
        update_connectivity(agents, r=neighbor_r)

        controls = []
        for agent in agents:
            control = reynolds_control(
                agent,
                agents,
                separation_weight=separation_weight,
                alignment_weight=alignment_weight,
                cohesion_weight=cohesion_weight)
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
        _emit_lock_from(step, fix, source)
