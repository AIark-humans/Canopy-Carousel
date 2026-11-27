"""Builds Canopy's local neighbor connections, chooses group leaders (roots), and models each
drone's camera.
"""

import itertools
import math
import random
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


Position = Tuple[float, float]

# Keep the camera model identical to the one in agent.py for a fair comparison.
SENSOR_PX = 640
JOHNSON_N50_DETECTION = 0.75
FALSE_POSITIVE_RATE = 0.005  # Per reading: 0.1 false alarms/s in expectation at 20 Hz.
BEARING_NOISE_STD_DEG = 0.5

AGENT_SPEED = 20.0


def _wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class CanopyAgent:
    """A Canopy drone can lead a group or follow another root. Its active flag controls the camera,
    not movement.
    """

    agent_id: int
    position: Position
    connections: List[Dict[str, object]] = field(default_factory=list)
    possible_neighbors: List[Dict[str, object]] = field(default_factory=list)
    root_status: bool = False
    tree_alignment: Optional[int] = None
    alignment_signal_strength: int = -1
    alignment_source_distance: float = float("inf")
    physically_reachable: bool = True
    velocity: Tuple[float, float] = (0.0, 0.0)
    received_root_motion: List[Dict[str, object]] = field(default_factory=list)

    fov_deg: float = 80.0
    sensor_px: int = SENSOR_PX
    n50: float = JOHNSON_N50_DETECTION
    false_positive_rate: float = FALSE_POSITIVE_RATE
    bearing_noise_std_deg: float = BEARING_NOISE_STD_DEG

    active: bool = True
    max_speed: float = AGENT_SPEED

    def send_position_general(self):
        return {"agent_id": self.agent_id, "position": self.position}

    def send_motion(self):
        return {
            "agent_id": self.agent_id,
            "position": self.position,
            "velocity": self.velocity,
            "root_status": self.root_status,
            "tree_alignment": self.tree_alignment,
        }

    def clear_root_motion(self):
        self.received_root_motion = []

    def receive_root_motion(self, packet):
        if not self.root_status:
            return False
        if not packet.get("root_status"):
            return False
        sender_id = int(packet["agent_id"])
        if sender_id == self.agent_id:
            return False
        self.received_root_motion.append(packet)
        return True

    def send_connection_count(self):
        return {"agent_id": self.agent_id, "connection_count": len(self.connections)}

    def reset_alignment(self):
        self.tree_alignment = None
        self.alignment_signal_strength = -1
        self.alignment_source_distance = float("inf")
        self.physically_reachable = True

    def receive_root_signal(self, origin_root_id, signal_strength, sender_position):
        """Prefer the strongest root signal. If signals tie, choose the closer sender, then the
        lower root ID.
        """
        if signal_strength < 0:
            return False

        if self.root_status and self.agent_id != origin_root_id:
            return False

        sender_distance = euclidean_distance(self.position, sender_position)

        if signal_strength > self.alignment_signal_strength:
            self.tree_alignment = origin_root_id
            self.alignment_signal_strength = signal_strength
            self.alignment_source_distance = sender_distance
            return True

        strength_tied = signal_strength == self.alignment_signal_strength
        if not strength_tied:
            return False

        closer_sender = sender_distance < self.alignment_source_distance - 1e-9
        if not closer_sender:
            distance_difference = abs(sender_distance - self.alignment_source_distance)
            distance_tied = distance_difference <= 1e-9
            if not distance_tied:
                return False

            current_root_id = self.tree_alignment
            root_has_priority = current_root_id is None or origin_root_id < current_root_id
            if not root_has_priority:
                return False

        self.tree_alignment = origin_root_id
        self.alignment_source_distance = sender_distance
        return True

    def position_query(self, agents, r):
        self.possible_neighbors = []
        for agent in agents:
            if agent.agent_id == self.agent_id:
                continue

            info = agent.send_position_general()
            distance = euclidean_distance(self.position, info["position"])
            if distance <= r:
                self.possible_neighbors.append(
                    {
                        "agent_id": info["agent_id"],
                        "position": info["position"],
                        "distance": distance,
                    })

        self.possible_neighbors.sort(key=lambda n: n["distance"])

    def position_query_with_expansion(self, agents, r, r_max, r_step=5.0):
        current_r = r
        self.position_query(agents, r=current_r)

        while not self.possible_neighbors and current_r < r_max:
            current_r = min(current_r + r_step, r_max)
            self.position_query(agents, r=current_r)

        return current_r

    def check_delaunay(self):
        """Use the Delaunay empty-circle rule to pick local neighbors; fall back to the nearest
        neighbor if no triangle qualifies.
        """
        self.connections = []
        if not self.possible_neighbors:
            return

        ordered_neighbors = sorted(
            self.possible_neighbors,
            key=lambda neighbor: neighbor["distance"])

        if len(ordered_neighbors) < 2:
            self._add_connection(ordered_neighbors[0])
            return

        valid_neighbor_ids = set()

        # Try circles through this drone and two neighbors; keep the links only if no other
        # queried drone is inside.
        for first_neighbor, second_neighbor in itertools.combinations(ordered_neighbors, 2):
            circle = circumcircle(
                self.position,
                first_neighbor["position"],
                second_neighbor["position"])
            if circle is None:
                continue

            center, radius = circle
            first_id = first_neighbor["agent_id"]
            second_id = second_neighbor["agent_id"]
            triangle_neighbor_ids = {first_id, second_id}
            has_inside_point = False

            for other in ordered_neighbors:
                if other["agent_id"] in triangle_neighbor_ids:
                    continue
                distance_to_center = euclidean_distance(center, other["position"])
                if distance_to_center < radius - 1e-9:
                    has_inside_point = True
                    break

            if has_inside_point:
                continue

            valid_neighbor_ids.add(first_id)
            valid_neighbor_ids.add(second_id)

        if valid_neighbor_ids:
            id_to_neighbor = {
                neighbor["agent_id"]: neighbor for neighbor in ordered_neighbors
            }
            for neighbor_id in valid_neighbor_ids:
                self._add_connection(id_to_neighbor[neighbor_id])
            return

        self._add_connection(ordered_neighbors[0])

    def _add_connection(self, neighbor):
        neighbor_id = neighbor["agent_id"]
        for connection in self.connections:
            if connection["agent_id"] == neighbor_id:
                return

        self.connections.append(
            {
                "agent_id": neighbor_id,
                "position": neighbor["position"],
            })

    def root_activate(self, agents, allow_tie_break_expansion=True):
        """A drone becomes a root if it has the most connections among itself and its neighbors.
        Ties may be broken by searching the entire swarm for an additional connection, not just
        the local query area. If that fails, the lowest ID wins.
        """
        if not self.connections:
            self.root_status = True
            return

        agent_map = {agent.agent_id: agent for agent in agents}
        local_group_counts = [
            (self.agent_id, len(self.connections)),
        ]

        for connection in self.connections:
            neighbor_id = int(connection["agent_id"])
            neighbor = agent_map.get(neighbor_id)
            if neighbor is None:
                continue

            neighbor_count = neighbor.send_connection_count()
            counted_agent_id = int(neighbor_count["agent_id"])
            connection_count = int(neighbor_count["connection_count"])
            local_group_counts.append((counted_agent_id, connection_count))

        highest_count = max(count for _, count in local_group_counts)
        highest_ids = [
            agent_id
            for agent_id, count in local_group_counts
            if count == highest_count
        ]

        if len(highest_ids) == 1:
            self.root_status = self.agent_id == highest_ids[0]
            return

        if self.agent_id not in highest_ids:
            self.root_status = False
            return

        tie_winner_id = None
        if allow_tie_break_expansion:
            tie_winner_id = self._resolve_root_tie_by_radius_expansion(
                agents=agents,
                tied_agent_ids=highest_ids)

        if tie_winner_id is None:
            tie_winner_id = min(highest_ids)

        self.root_status = self.agent_id == tie_winner_id

    def _resolve_root_tie_by_radius_expansion(self, agents, tied_agent_ids):
        agent_map = {agent.agent_id: agent for agent in agents}
        tied_agents = []
        for agent_id in sorted(tied_agent_ids):
            if agent_id in agent_map:
                tied_agents.append(agent_map[agent_id])

        if not tied_agents:
            return None

        max_distance = 0.0
        for agent in agents:
            distance = euclidean_distance(self.position, agent.position)
            if distance > max_distance:
                max_distance = distance

        radius_step = 1.0
        radius = radius_step
        while radius <= max_distance + 1e-9:
            # Expand the search until a tied drone can add a connection it did not have before.
            best_global_choice = None
            for tied_agent in tied_agents:
                connected_ids = {
                    int(connection["agent_id"])
                    for connection in tied_agent.connections
                }
                nearest_candidate = None

                for other in agents:
                    if other.agent_id == tied_agent.agent_id:
                        continue
                    if other.agent_id in connected_ids:
                        continue

                    distance = euclidean_distance(tied_agent.position, other.position)
                    within_radius = distance <= radius
                    if within_radius and (
                        nearest_candidate is None or distance < nearest_candidate[0]
                    ):
                        nearest_candidate = (distance, other)

                if nearest_candidate is None:
                    continue

                candidate_distance, chosen = nearest_candidate
                choice = (
                    candidate_distance,
                    chosen.agent_id,
                    tied_agent.agent_id,
                    tied_agent,
                    chosen,
                )
                if best_global_choice is None or choice < best_global_choice:
                    best_global_choice = choice

            if best_global_choice is not None:
                _, _, _, winner_agent, chosen_neighbor = best_global_choice
                # Add the link in both directions so both drones agree on the connection.
                winner_agent._add_connection(
                    {
                        "agent_id": chosen_neighbor.agent_id,
                        "position": chosen_neighbor.position,
                    })
                chosen_neighbor._add_connection(
                    {
                        "agent_id": winner_agent.agent_id,
                        "position": winner_agent.position,
                    })
                return winner_agent.agent_id

            radius += radius_step

        return None

    # This camera code is duplicated because CanopyAgent does not inherit from Agent.
    # Changes to the camera model need to be made in both files.

    def heading(self):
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
        """Being in the camera's view does not guarantee detection."""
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
        """Approximate the width of one pixel on the target at this distance."""
        if distance <= 0.0:
            return 0.0
        half_pixel_angle = math.radians(self.fov_deg) / (2.0 * self.sensor_px)
        return 2.0 * distance * math.tan(half_pixel_angle)

    def detection_probability(self, distance, target_dc):
        """Estimate detection probability from the apparent size of the target using the Johnson
        model.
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
        # Use log odds to avoid overflow when the apparent target size is very large.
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

    def random_bearing_in_view(self):
        if not self.active:
            return None
        heading = self.heading()
        if heading is None:
            return None
        half_fov = math.radians(self.fov_deg) / 2.0
        return heading + random.uniform(-half_fov, half_fov)


def euclidean_distance(p1, p2):
    offset_x = p1[0] - p2[0]
    offset_y = p1[1] - p2[1]
    return math.hypot(offset_x, offset_y)


def circumcircle(a, b, c):
    """Return no circle when the three points lie on a straight line."""
    ax, ay = a
    bx, by = b
    cx, cy = c

    by_minus_cy = by - cy
    cy_minus_ay = cy - ay
    ay_minus_by = ay - by
    denominator = 2 * (ax * by_minus_cy + bx * cy_minus_ay + cx * ay_minus_by)
    if abs(denominator) < 1e-12:
        return None

    a_squared = ax * ax + ay * ay
    b_squared = bx * bx + by * by
    c_squared = cx * cx + cy * cy

    center_x = (
        a_squared * by_minus_cy
        + b_squared * cy_minus_ay
        + c_squared * ay_minus_by
    ) / denominator
    center_y = (
        a_squared * (cx - bx)
        + b_squared * (ax - cx)
        + c_squared * (bx - ax)
    ) / denominator

    center = (center_x, center_y)
    radius = euclidean_distance(center, a)
    return center, radius
