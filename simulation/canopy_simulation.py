"""Canopy groups drones into trees. The roots keep their cameras on and wake the rest of their
group when they receive consistent target sightings.
"""

from __future__ import annotations

import math
import random
import warnings
from collections import deque
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

from canopy_agent import AGENT_SPEED, CanopyAgent
from simulation import (
    LOCK_SOURCE_HELD_PREFIX,
    LOCK_SOURCE_NONE,
    AgentDetection,
    LockObservation,
    _bearing_sources,
    _triangulate_classified,
    collect_swarm_bearings,
)
from target import Target


Position = Tuple[float, float]

QUERY_RADIUS = 1.0  # Starting radius for finding a neighbor; the search can grow to R_MAX.
R_MAX = 150.0  # Maximum initial neighbor-query radius in meters.
ROOT_COUPLING_WEIGHT = 1.2  # Extra attraction and velocity matching between roots.
EDGE_AVOIDANCE_WEIGHT = 8.0
EDGE_MARGIN_FRAC = 0.15  # Start steering away from a wall within this fraction of the arena width.
BEARING_SEEK_WEIGHT = 2.5  # How strongly a drone turns toward its most recent camera report.

# Require several similar reports before waking a group, but only misses to turn it off.
# Five readings are 0.25 seconds at 20 Hz.
ROOT_LOCK_ACQUIRE_STEPS = 5
ROOT_LOCK_RELEASE_STEPS = 5
ROOT_LOCK_BEARING_TOLERANCE_DEG = 10.0
ROOT_LOCK_BEARING_TOLERANCE = math.radians(ROOT_LOCK_BEARING_TOLERANCE_DEG)


def _wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class _RootLockState:
    last_bearing: Optional[float] = None
    acquire_streak: int = 0
    locked: bool = False
    miss_streak: int = 0


class _RootBearingLockTracker:
    """Track whether each root has seen enough consistent reports to wake its group, or enough
    misses to turn the group off.
    """

    def __init__(
        self,
        acquire_steps=ROOT_LOCK_ACQUIRE_STEPS,
        release_steps=ROOT_LOCK_RELEASE_STEPS):
        if acquire_steps < 1 or release_steps < 1:
            raise ValueError("acquire_steps and release_steps must be at least 1")
        self.acquire_steps = acquire_steps
        self.release_steps = release_steps
        self._states = {}

    def _state(self, root_id):
        state = self._states.get(root_id)
        if state is None:
            state = _RootLockState()
            self._states[root_id] = state
        return state

    def locked_root_ids(self):
        return {root_id for root_id, state in self._states.items() if state.locked}

    def describe(self, root_id):
        state = self._states.get(root_id)
        if state is None:
            return "idle"
        if state.locked:
            if state.miss_streak > 0:
                return f"locked ({state.miss_streak}/{self.release_steps} misses)"
            return "locked"
        if state.acquire_streak > 0:
            return f"acquiring {state.acquire_streak}/{self.acquire_steps}"
        return "idle"

    def update(self, agents, details):
        reports = {
            detail.agent_id: detail.reported_bearing
            for detail in details
        }
        for agent in agents:
            if not agent.root_status:
                continue
            reported_bearing = reports.get(agent.agent_id)
            self._update_root(agent.agent_id, reported_bearing)
        return self.locked_root_ids()

    def _update_root(self, root_id, bearing):
        state = self._state(root_id)
        # Once a root is locked, any new report keeps the group awake; only consecutive misses
        # release it.
        if state.locked:
            if bearing is not None:
                state.miss_streak = 0
                state.last_bearing = bearing
                return

            state.miss_streak += 1
            if state.miss_streak >= self.release_steps:
                state.locked = False
                state.acquire_streak = 0
                state.miss_streak = 0
                state.last_bearing = None
            return

        if bearing is None:
            state.acquire_streak = 0
            state.last_bearing = None
            return

        if state.last_bearing is None:
            state.acquire_streak = 1
        else:
            # Wrap the angle difference so crossing the -pi/pi boundary does not look like a
            # sudden turn.
            bearing_change = abs(_wrap_angle(bearing - state.last_bearing))
            if bearing_change <= ROOT_LOCK_BEARING_TOLERANCE:
                state.acquire_streak += 1
            else:
                state.acquire_streak = 1

        state.last_bearing = bearing
        if state.acquire_streak >= self.acquire_steps:
            state.locked = True
            state.miss_streak = 0


def _apply_tree_activity(agents, locked_root_ids):
    for agent in agents:
        if agent.root_status:
            agent.active = True
        else:
            agent.active = agent.tree_alignment in locked_root_ids


def generate_canopy_agents(n_agents=20, world_size=500.0, seed=None, spawn_size=30.0):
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
        agent = CanopyAgent(agent_id=agent_id, position=(spawn_x, spawn_y))
        agents.append(agent)
    return agents


def build_local_connections(agents, r, r_max=None, r_step=1.0):
    """Build the initial neighbor network, choose roots, and assign the drones to groups."""
    query_limit = r
    if r_max is not None:
        query_limit = r_max

    for agent in agents:
        agent.position_query_with_expansion(agents, r=r, r_max=query_limit, r_step=r_step)

    for agent in agents:
        agent.check_delaunay()

    # The first election can add links to break ties, so vote again using the final connections.
    for agent in agents:
        agent.root_activate(agents)

    for agent in agents:
        agent.root_activate(agents, allow_tie_break_expansion=False)

    assign_tree_alignments(agents, initial_signal_strength=5)


def exchange_root_motion(agents):
    for agent in agents:
        agent.clear_root_motion()

    roots = [agent for agent in agents if agent.root_status]
    for sender in roots:
        packet = sender.send_motion()
        for receiver in roots:
            receiver.receive_root_motion(packet)


def _unit_velocity(vector, speed):
    norm = np.linalg.norm(vector)
    if norm < 1e-9:
        return np.array([speed, 0.0], dtype=float)
    return vector / norm * speed


def assign_tree_alignments(agents, initial_signal_strength=5):
    """Spread root signals through the neighbor network to assign each drone to a group."""
    agent_map = {agent.agent_id: agent for agent in agents}
    adjacency = {agent.agent_id: set() for agent in agents}

    for agent in agents:
        for connection in agent.connections:
            neighbor_id = int(connection["agent_id"])
            if neighbor_id not in adjacency:
                continue
            adjacency[agent.agent_id].add(neighbor_id)
            adjacency[neighbor_id].add(agent.agent_id)

    for agent in agents:
        agent.reset_alignment()

    queue = deque()
    root_agents = [agent for agent in agents if agent.root_status]
    if not root_agents and agents:
        emergency_root = min(agents, key=lambda agent: (-len(agent.connections), agent.agent_id))
        emergency_root.root_status = True
        root_agents = [emergency_root]

    for root_agent in root_agents:
        root_agent.receive_root_signal(
            root_agent.agent_id,
            initial_signal_strength,
            root_agent.position)
        root_id = root_agent.agent_id
        queue.append((root_id, root_id, initial_signal_strength))

    while queue:
        current_id, origin_root_id, current_strength = queue.popleft()
        current_agent = agent_map.get(current_id)
        if current_agent is None:
            continue

        # Each relay weakens the signal down to zero, so nearby roots in the network usually win.
        next_strength = max(current_strength - 1, 0)
        for neighbor_id in adjacency.get(current_id, set()):
            neighbor = agent_map.get(neighbor_id)
            if neighbor is None:
                continue
            did_update = neighbor.receive_root_signal(
                origin_root_id,
                next_strength,
                current_agent.position)
            if did_update:
                queue.append((neighbor.agent_id, origin_root_id, next_strength))

    aligned_agents = [agent for agent in agents if agent.tree_alignment is not None]
    if not aligned_agents:
        return

    for agent in agents:
        if agent.tree_alignment is not None:
            continue

        nearest_aligned = min(
            aligned_agents,
            key=lambda other: (
                (agent.position[0] - other.position[0]) ** 2
                + (agent.position[1] - other.position[1]) ** 2
            ))
        agent.tree_alignment = nearest_aligned.tree_alignment
        agent.alignment_signal_strength = 0
        agent.alignment_source_distance = math.hypot(
            agent.position[0] - nearest_aligned.position[0],
            agent.position[1] - nearest_aligned.position[1])
        # This drone has a group assignment but no connected path to a root.
        agent.physically_reachable = False


def simulate_canopy_motion(
    agents,
    world_size,
    n_steps,
    dt,
    target,
    separation_weight,
    alignment_weight,
    cohesion_weight,
    speed=AGENT_SPEED,
    query_radius=QUERY_RADIUS,
    query_radius_max=R_MAX,
    root_coupling_weight=ROOT_COUPLING_WEIGHT,
    edge_avoidance_weight=EDGE_AVOIDANCE_WEIGHT,
    edge_margin_frac=EDGE_MARGIN_FRAC,
    bearing_seek_weight=BEARING_SEEK_WEIGHT,
    on_lock=None,
    on_sense=None,
    root_lock_acquire_steps=ROOT_LOCK_ACQUIRE_STEPS,
    root_lock_release_steps=ROOT_LOCK_RELEASE_STEPS,
    root_channel=None):
    """Build the trees once, sense at the starting positions, then use the latest camera reports to
    steer the next movement step.
    """
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        build_local_connections(agents, r=query_radius, r_max=query_radius_max, r_step=2.0)

    transport = None
    if root_channel is not None:
        from root_channel import RootMotionTransport

        roots = [agent for agent in agents if agent.root_status]
        transport = RootMotionTransport(root_channel, roots)

    for agent in agents:
        agent.max_speed = speed
        if agent.velocity == (0.0, 0.0):
            heading = np.random.uniform(-1.0, 1.0, size=2)
            velocity = _unit_velocity(heading, agent.max_speed)
            agent.velocity = (float(velocity[0]), float(velocity[1]))

    last_lock = None
    last_source = None
    pending_bearings = {}
    edge_margin = world_size * edge_margin_frac
    upper_edge_margin_start = world_size - edge_margin
    root_lock_tracker = _RootBearingLockTracker(
        acquire_steps=root_lock_acquire_steps,
        release_steps=root_lock_release_steps)
    _apply_tree_activity(agents, set())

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

    def sense_and_emit(step):
        nonlocal pending_bearings
        # Use the cameras selected on the previous step; new sightings affect the next reading.
        locked_now = root_lock_tracker.locked_root_ids()
        bearings, details = collect_swarm_bearings(agents, target, world_size)
        bearing_sources = _bearing_sources(details)
        fix, source = _triangulate_classified(bearings, bearing_sources)
        emit_lock(step, fix, source)

        pending_bearings = {
            detail.agent_id: detail.reported_bearing
            for detail in details
        }
        if on_sense is not None:
            on_sense(step, agents, details, locked_now, target, root_lock_tracker)

        locked_roots = root_lock_tracker.update(agents, details)
        _apply_tree_activity(agents, locked_roots)

    sense_and_emit(0)

    for step in range(1, n_steps + 1):
        if transport is None:
            exchange_root_motion(agents)
        else:
            transport.exchange(step)
        agent_map = {agent.agent_id: agent for agent in agents}

        # Calculate every drone's next velocity before moving any of them.
        new_velocities = {}
        for agent in agents:
            current_position = np.array(agent.position, dtype=float)
            current_velocity = np.array(agent.velocity, dtype=float)

            neighbors = []
            for connection in agent.connections:
                neighbor_id = int(connection["agent_id"])
                neighbor = agent_map.get(neighbor_id)
                if neighbor is not None:
                    neighbors.append(neighbor)

            steering = np.zeros(2, dtype=float)
            if not neighbors:
                # A small random turn keeps an isolated drone from flying in exactly the same
                # direction forever.
                steering += np.random.uniform(-0.3, 0.3, size=2)
            else:
                separation = np.zeros(2, dtype=float)
                cohesion_sum = np.zeros(2, dtype=float)
                alignment_sum = np.zeros(2, dtype=float)
                for neighbor in neighbors:
                    neighbor_position = np.array(neighbor.position, dtype=float)
                    neighbor_velocity = np.array(neighbor.velocity, dtype=float)
                    offset = current_position - neighbor_position
                    distance = np.linalg.norm(offset)
                    if distance > 1e-9:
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
                steering += separation_term + alignment_term + cohesion_term

            # Members follow their own root in addition to their immediate neighbors.
            if not agent.root_status and agent.tree_alignment is not None:
                own_root = agent_map.get(agent.tree_alignment)
                if own_root is not None and own_root.agent_id != agent.agent_id:
                    root_velocity = np.array(own_root.velocity, dtype=float)
                    root_velocity_offset = root_velocity - current_velocity
                    steering += alignment_weight * root_velocity_offset

            # Roots share movement with one another to keep the groups moving together.
            if agent.root_status and agent.received_root_motion:
                peer_positions = np.zeros(2, dtype=float)
                peer_velocities = np.zeros(2, dtype=float)
                for packet in agent.received_root_motion:
                    peer_positions += np.array(packet["position"], dtype=float)
                    peer_velocities += np.array(packet["velocity"], dtype=float)
                peer_count = len(agent.received_root_motion)
                peer_cohesion = peer_positions / peer_count - current_position
                peer_alignment = peer_velocities / peer_count - current_velocity
                peer_steering = (
                    alignment_weight * peer_alignment + cohesion_weight * peer_cohesion
                )
                steering += root_coupling_weight * peer_steering

            reported_bearing = pending_bearings.get(agent.agent_id)
            if reported_bearing is not None:
                bearing_direction = np.array(
                    [math.cos(reported_bearing), math.sin(reported_bearing)],
                    dtype=float)
                desired_velocity = bearing_direction * agent.max_speed
                bearing_velocity_offset = desired_velocity - current_velocity
                steering += bearing_seek_weight * bearing_velocity_offset

            # Push drones inward gradually as they approach the wall.
            edge_push = np.zeros(2, dtype=float)
            for axis in (0, 1):
                coordinate = current_position[axis]
                if coordinate < edge_margin:
                    edge_push[axis] = (edge_margin - coordinate) / edge_margin
                elif coordinate > upper_edge_margin_start:
                    penetration = coordinate - upper_edge_margin_start
                    edge_push[axis] = -(penetration / edge_margin)

            steering += edge_avoidance_weight * edge_push

            candidate_velocity = current_velocity + steering * dt
            new_velocities[agent.agent_id] = _unit_velocity(candidate_velocity, agent.max_speed)

        for agent in agents:
            velocity = new_velocities[agent.agent_id]
            position = np.array(agent.position, dtype=float) + velocity * dt
            for axis in (0, 1):
                if position[axis] < 0.0:
                    position[axis] = -position[axis]
                    velocity[axis] *= -1.0
                elif position[axis] > world_size:
                    position[axis] = 2.0 * world_size - position[axis]
                    velocity[axis] *= -1.0

            agent.position = (float(position[0]), float(position[1]))
            cruise_velocity = _unit_velocity(velocity, agent.max_speed)
            agent.velocity = tuple(float(component) for component in cruise_velocity)

        target.step(dt, world_size)
        sense_and_emit(step)


def self_check_root_lock_tracker():

    @dataclass
    class _ProbeAgent:
        agent_id: int
        root_status: bool
        tree_alignment: Optional[int]
        active: bool = True

    def _detail(agent_id, bearing):
        return AgentDetection(
            agent_id=agent_id,
            in_fov=bearing is not None,
            detection_prob=0.0,
            true_detected=False,
            false_positive=bearing is not None,
            reported_bearing=bearing)

    def _step(tracker, agents, reports):
        details = [_detail(agent.agent_id, reports.get(agent.agent_id)) for agent in agents]
        locked = tracker.update(agents, details)  # type: ignore[arg-type]
        _apply_tree_activity(agents, locked)  # type: ignore[arg-type]
        return locked

    root_a = _ProbeAgent(1, True, 1)
    member_a = _ProbeAgent(2, False, 1)
    root_b = _ProbeAgent(3, True, 3)
    member_b = _ProbeAgent(4, False, 3)
    agents = [root_a, member_a, root_b, member_b]
    tracker = _RootBearingLockTracker()
    _apply_tree_activity(agents, set())  # type: ignore[arg-type]
    assert root_a.active and root_b.active
    assert not member_a.active and not member_b.active

    similar = 0.1
    for _ in range(ROOT_LOCK_ACQUIRE_STEPS - 1):
        locked = _step(tracker, agents, {1: similar, 3: None})
        assert 1 not in locked
        assert member_a.active is False
        assert member_b.active is False
        assert root_a.active and root_b.active

    locked = _step(tracker, agents, {1: similar + 0.01, 3: None})
    assert 1 in locked
    assert member_a.active is True
    assert member_b.active is False
    assert root_a.active and root_b.active

    locked = _step(tracker, agents, {1: None, 3: None})
    assert 1 in locked
    assert member_a.active is True

    locked = _step(tracker, agents, {1: similar + 1.5, 3: None})
    assert 1 in locked
    assert member_a.active is True

    for _ in range(ROOT_LOCK_RELEASE_STEPS - 1):
        locked = _step(tracker, agents, {1: None, 3: None})
        assert 1 in locked
        assert member_a.active is True

    locked = _step(tracker, agents, {1: None, 3: None})
    assert 1 not in locked
    assert member_a.active is False
    assert root_a.active is True

    jump_tracker = _RootBearingLockTracker()
    jump_agents = [_ProbeAgent(1, True, 1), _ProbeAgent(2, False, 1)]
    _apply_tree_activity(jump_agents, set())  # type: ignore[arg-type]
    _step(jump_tracker, jump_agents, {1: 0.0})
    _step(jump_tracker, jump_agents, {1: 0.01})
    locked = _step(jump_tracker, jump_agents, {1: math.pi})
    assert 1 not in locked
    for _ in range(ROOT_LOCK_ACQUIRE_STEPS - 2):
        locked = _step(jump_tracker, jump_agents, {1: math.pi})
        assert 1 not in locked
    locked = _step(jump_tracker, jump_agents, {1: math.pi})
    assert 1 in locked
    assert jump_agents[1].active is True

    two = _RootBearingLockTracker(acquire_steps=2, release_steps=2)
    two_agents = [_ProbeAgent(1, True, 1), _ProbeAgent(2, False, 1)]
    _apply_tree_activity(two_agents, set())  # type: ignore[arg-type]
    locked = _step(two, two_agents, {1: 0.0})
    assert 1 not in locked
    assert two_agents[1].active is False
    locked = _step(two, two_agents, {1: 0.01})
    assert 1 in locked
    assert two_agents[1].active is True
    locked = _step(two, two_agents, {1: None})
    assert 1 in locked
    locked = _step(two, two_agents, {1: None})
    assert 1 not in locked
    assert two_agents[1].active is False
    assert two_agents[0].active is True

