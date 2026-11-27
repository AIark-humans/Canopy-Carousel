"""Belief Diffusion uses the same flocking and camera rules as Olfati-Saber, but each drone follows
its own estimate of the target instead of a shared leader. Swarm-wide triangulation is only used
to score the run.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

from agent import AGENT_SPEED, Agent, OlfatiSaberParams, VirtualLeader
from simulation import (
    LOCK_SOURCE_HELD_PREFIX,
    LOCK_SOURCE_NONE,
    AgentDetection,
    LockObservation,
    _bearing_sources,
    _reflect_at_walls,
    _triangulate_classified,
    collect_swarm_bearings,
    update_connectivity,
)
from target import Target


Position = Tuple[float, float]

# Use the same initial distance guess as Carousel because a single camera cannot measure range.
SIGHT_LOOKAHEAD_M = 120.0
MIN_RAY_AHEAD_M = 5.0

W_FRESH = 4.0
W_DIFFUSED = 1.0


@dataclass
class BeliefAgent(Agent):
    """Each drone keeps a target estimate and remembers whether it came from a new camera report
    this step.
    """

    belief: Optional[Position] = None
    belief_fresh: bool = False

    def ingest_local_sense(self, bearing):
        """A missed detection does not erase the last target estimate."""
        if bearing is None:
            self.belief_fresh = False
            return
        self.belief = project_belief_onto_ray(self.belief, self.position, bearing)
        self.belief_fresh = True

    def belief_control(self, params):
        """Steer toward this drone's own target estimate, if it has one."""
        if self.belief is None:
            return (0.0, 0.0)

        position_offset_x = self.position[0] - self.belief[0]
        position_offset_y = self.position[1] - self.belief[1]
        control_x = (
            -params.c1_gamma * position_offset_x
            - params.c2_gamma * self.velocity[0]
        )
        control_y = (
            -params.c1_gamma * position_offset_y
            - params.c2_gamma * self.velocity[1]
        )
        return (control_x, control_y)

    def compute_control(self, agents, leader=None, params=None):
        """The shared leader argument is ignored because each drone has its own target estimate."""
        if params is None:
            raise TypeError("params is required")
        alpha_x, alpha_y = self.alpha_control(agents, params)
        belief_x, belief_y = self.belief_control(params)
        return (alpha_x + belief_x, alpha_y + belief_y)


def generate_belief_agents(n_agents=20, world_size=500.0, seed=None, spawn_size=30.0):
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
        agent = BeliefAgent(agent_id=agent_id, position=(spawn_x, spawn_y))
        agents.append(agent)
    return agents


def project_belief_onto_ray(guess, origin, bearing):
    """A camera gives a direction, not a distance. Start 120 m along that direction, or move the
    previous estimate onto the new line of sight, at least 5 m in front of the camera.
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


def ingest_swarm_sense(agents, details):
    bearings = {detail.agent_id: detail.reported_bearing for detail in details}
    for agent in agents:
        agent.ingest_local_sense(bearings.get(agent.agent_id))


def diffuse_beliefs(agents):
    """Average the target estimates from a drone and its connected neighbors. New camera reports
    get four times the weight of older or shared estimates. Drones with no estimate contribute
    nothing, and shared estimates count as old on the next step.
    """
    # Read everyone's old estimates first so information cannot spread faster just because of
    # loop order.
    snapshot = {}
    for agent in agents:
        if agent.belief is None:
            continue
        weight = W_DIFFUSED
        if agent.belief_fresh:
            weight = W_FRESH

        snapshot[agent.agent_id] = (agent.belief, weight)

    agent_map = {agent.agent_id: agent for agent in agents}
    new_beliefs = {}

    for agent in agents:
        weighted_x = 0.0
        weighted_y = 0.0
        weight_sum = 0.0

        own_belief = snapshot.get(agent.agent_id)
        if own_belief is not None:
            belief_position, weight = own_belief
            weighted_x += weight * belief_position[0]
            weighted_y += weight * belief_position[1]
            weight_sum += weight

        for connection in agent.connections:
            neighbor_id = int(connection["agent_id"])
            neighbor = agent_map.get(neighbor_id)
            if neighbor is None:
                continue

            neighbor_belief = snapshot.get(neighbor.agent_id)
            if neighbor_belief is None:
                continue

            belief_position, weight = neighbor_belief
            weighted_x += weight * belief_position[0]
            weighted_y += weight * belief_position[1]
            weight_sum += weight

        if weight_sum <= 0.0:
            new_beliefs[agent.agent_id] = None
        else:
            new_beliefs[agent.agent_id] = (
                weighted_x / weight_sum,
                weighted_y / weight_sum,
            )

    # Clear the fresh flag after sharing so the same camera report is not repeatedly given extra
    # weight.
    for agent in agents:
        agent.belief = new_beliefs[agent.agent_id]
        agent.belief_fresh = False


def _seed_cruise_velocity(agent, speed):
    if agent.velocity != (0.0, 0.0):
        return
    direction = np.random.uniform(-1.0, 1.0, size=2)
    norm = float(np.linalg.norm(direction))
    if norm > 1e-9:
        unit = direction / norm * speed
        agent.velocity = (float(unit[0]), float(unit[1]))
    else:
        agent.velocity = (speed, 0.0)


def simulate_belief_motion(
    agents,
    params,
    world_size,
    n_steps,
    dt,
    target,
    agent_max_speed=AGENT_SPEED,
    on_lock=None):
    """Update connections and share estimates before moving. Then take new camera readings. The
    separate swarm-wide triangulation measures performance but never steers the drones.
    """
    for agent in agents:
        agent.max_speed = agent_max_speed
        _seed_cruise_velocity(agent, agent_max_speed)

    last_lock = None
    last_source = None

    def _emit_lock_from(step, fix, source):
        nonlocal last_lock, last_source
        if on_lock is None:
            return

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

    def _sense_ingest_lock(step):
        bearings, details = collect_swarm_bearings(agents, target, world_size)
        ingest_swarm_sense(agents, details)
        bearing_sources = _bearing_sources(details)
        fix, source = _triangulate_classified(bearings, bearing_sources)
        _emit_lock_from(step, fix, source)

    update_connectivity(agents, r=params.r)
    _sense_ingest_lock(0)
    diffuse_beliefs(agents)

    for step in range(1, n_steps + 1):
        update_connectivity(agents, r=params.r)
        diffuse_beliefs(agents)

        controls = []
        for agent in agents:
            control = agent.compute_control(agents, None, params)
            controls.append(control)

        for agent, control in zip(agents, controls):
            agent.step(control, dt, max_speed=agent_max_speed)
            agent.position, agent.velocity = _reflect_at_walls(
                agent.position,
                agent.velocity,
                world_size)

        target.step(dt, world_size)
        _sense_ingest_lock(step)


def self_check_belief_diffusion():
    origin = (0.0, 0.0)
    seeded = project_belief_onto_ray(None, origin, 0.0)
    assert abs(seeded[0] - SIGHT_LOOKAHEAD_M) < 1e-6
    assert abs(seeded[1]) < 1e-6
    slid = project_belief_onto_ray((10.0, 10.0), origin, 0.0)
    assert abs(slid[0] - 10.0) < 1e-6
    assert abs(slid[1]) < 1e-6

    a = BeliefAgent(agent_id=1, position=(0.0, 0.0), belief=(0.0, 0.0), belief_fresh=True)
    b = BeliefAgent(agent_id=2, position=(1.0, 0.0), belief=(10.0, 0.0), belief_fresh=False)
    c = BeliefAgent(agent_id=3, position=(2.0, 0.0), belief=None, belief_fresh=False)
    a.connections = [{"agent_id": 2, "position": b.position}]
    b.connections = [
        {"agent_id": 1, "position": a.position},
        {"agent_id": 3, "position": c.position},
    ]
    c.connections = [{"agent_id": 2, "position": b.position}]
    diffuse_beliefs([a, b, c])

    assert a.belief is not None
    assert abs(a.belief[0] - 2.0) < 1e-6
    assert abs(a.belief[1]) < 1e-6
    assert a.belief_fresh is False

    assert b.belief is not None
    assert abs(b.belief[0] - 2.0) < 1e-6

    # C should receive B's old estimate, not the one B just calculated.
    assert c.belief is not None
    assert abs(c.belief[0] - 10.0) < 1e-6
    assert abs(c.belief[1]) < 1e-6

    lonely = BeliefAgent(agent_id=4, position=(0.0, 0.0))
    diffuse_beliefs([lonely])
    assert lonely.belief is None

    params = OlfatiSaberParams()
    blind = BeliefAgent(agent_id=5, position=(0.0, 0.0), velocity=(0.0, 0.0))
    assert blind.belief_control(params) == (0.0, 0.0)

    seeker = BeliefAgent(agent_id=6, position=(0.0, 0.0), velocity=(0.0, 0.0), belief=(10.0, 0.0))
    pull = seeker.belief_control(params)
    assert pull[0] > 0.0
    assert abs(pull[1]) < 1e-9


if __name__ == "__main__":
    self_check_belief_diffusion()
    print("belief diffusion self-check OK")
