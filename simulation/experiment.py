"""Run one trial using shared seeds, the same scoring rule, and the same camera cost calculation
for all four methods.
"""

import math
import random

import numpy as np

from agent import AGENT_SPEED, OlfatiSaberParams
from belief_agent import generate_belief_agents, simulate_belief_motion
from canopy_simulation import (
    ROOT_LOCK_ACQUIRE_STEPS,
    ROOT_LOCK_RELEASE_STEPS,
    generate_canopy_agents,
    simulate_canopy_motion,
)
from carousel import generate_carousel_agents, simulate_carousel_motion
from simulation import (
    LOCK_SOURCE_ACTUAL,
    LockObservation,
    generate_agents,
    simulate_alpha_gamma_motion,
    virtual_leader_at_swarm,
)
from target import spawn_target


TIME_STEP_S = 0.05
MAX_STEPS = 18_000  # 900 seconds at 0.05 seconds per step.
METHODS = ("carousel", "canopy_iter60", "belief_diffusion", "olfati_saber")

# These Canopy weights were chosen before the final comparison.
CANOPY_WEIGHTS = (2.142, 1.213, 0.493)  # Separation, alignment, cohesion.
CAROUSEL_WEIGHTS = (1.0, 0.5, 0.0)


class FirstAcquisition(Exception):
    """An exception used to exit the simulation immediately when the target is found."""


def run_trial(method, cameras, seed, arena_side_m, swarm_size, steps=MAX_STEPS):
    """For Carousel and Canopy, cameras=0 is just a CSV label: their actual number of active
    cameras changes during the run.
    """
    if method not in METHODS:
        raise ValueError(f"Unknown method: {method}")

    uses_dynamic_cameras = method in ("carousel", "canopy_iter60")
    if uses_dynamic_cameras:
        if cameras != 0:
            raise ValueError("Dynamic methods require cameras=0")
    elif not 2 <= cameras <= min(20, swarm_size):
        raise ValueError("Baseline camera count must be between 2 and min(20, N)")

    # Keep the order of random initialization so the saved runs can be reproduced.
    random.seed(seed)
    np.random.seed(seed)
    target = spawn_target(world_size=arena_side_m, drone_max_speed=AGENT_SPEED, seed=seed)
    spawn_arguments = {
        "n_agents": swarm_size,
        "world_size": arena_side_m,
        "seed": seed,
        "spawn_size": 30.0,
    }

    if method == "carousel":
        agents = generate_carousel_agents(**spawn_arguments)
    elif method == "canopy_iter60":
        agents = generate_canopy_agents(**spawn_arguments)
    elif method == "belief_diffusion":
        agents = generate_belief_agents(**spawn_arguments)
    else:
        agents = generate_agents(**spawn_arguments)

    if method in ("belief_diffusion", "olfati_saber"):
        for agent in agents:
            agent.active = agent.agent_id <= cameras

    leader = virtual_leader_at_swarm(agents)
    drone_seconds = 0.0
    acquisition_step = None

    def score(observation):
        nonlocal drone_seconds, acquisition_step
        # Each active camera adds one time step of sensing cost, including the reading at step zero.
        active_cameras = sum(agent.active for agent in agents)
        step_cost = active_cameras * TIME_STEP_S
        drone_seconds = round(drone_seconds + step_cost, 10)

        # Only a new position from real detections qualifies; held or false estimates do not count.
        if observation.source != LOCK_SOURCE_ACTUAL:
            return
        if observation.position is None:
            return

        error_m = math.dist(observation.position, observation.target_position)
        if error_m <= 1.0:
            acquisition_step = observation.step
            raise FirstAcquisition

    simulation_arguments = {
        "world_size": arena_side_m,
        "n_steps": steps,
        "dt": TIME_STEP_S,
        "target": target,
        "on_lock": score,
    }
    try:
        if method == "carousel":
            separation, alignment, cohesion = CAROUSEL_WEIGHTS
            simulate_carousel_motion(
                agents,
                separation_weight=separation,
                alignment_weight=alignment,
                cohesion_weight=cohesion,
                speed=AGENT_SPEED,
                **simulation_arguments)
        elif method == "canopy_iter60":
            separation, alignment, cohesion = CANOPY_WEIGHTS
            simulate_canopy_motion(
                agents,
                separation_weight=separation,
                alignment_weight=alignment,
                cohesion_weight=cohesion,
                speed=AGENT_SPEED,
                root_lock_acquire_steps=ROOT_LOCK_ACQUIRE_STEPS,
                root_lock_release_steps=ROOT_LOCK_RELEASE_STEPS,
                **simulation_arguments)
        elif method == "belief_diffusion":
            simulate_belief_motion(
                agents,
                OlfatiSaberParams(),
                agent_max_speed=AGENT_SPEED,
                **simulation_arguments)
        else:
            simulate_alpha_gamma_motion(
                agents,
                leader,
                OlfatiSaberParams(),
                agent_max_speed=AGENT_SPEED,
                verbose=False,
                record_trajectory=False,
                **simulation_arguments)
    except FirstAcquisition:
        pass

    success = acquisition_step is not None
    elapsed_steps = steps
    if acquisition_step is not None:
        elapsed_steps = acquisition_step

    return {
        "run_seed": seed,
        "arena_side_m": arena_side_m,
        "swarm_size": swarm_size,
        "case_id": method,
        "num_active_drones": cameras,
        "success": success,
        "drone_seconds": drone_seconds,
        "elapsed_time_s": elapsed_steps * TIME_STEP_S,
    }
