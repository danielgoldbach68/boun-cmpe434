"""Your controller for the course project: edit this file, not simulate.py.

simulate.py creates one Controller after building the dungeon, then calls control() once per
physics step (every 2 ms) to get the wheel speeds. Everything the robot may use is here:

    m, d   MuJoCo model and data. Names of robot parts start with "robot-", e.g.
           d.sensor("robot-laser00").data   laser ranges, 19 beams from right (00) to left (18),
                                            10 degrees apart, -1 when nothing is within 10 m
           d.sensor("robot-sonar_left").data, "robot-sonar_back", "robot-sonar_right" (4 m)
           d.sensor("robot-imu_accel").data, "robot-imu_gyro", "robot-imu_quat"
           d.body("robot-base_link").xpos, .xquat   pose of the base
           d.site("finish").xpos                    center of the finish tile
           d.time                                   simulation time (s)
    tiles  the dungeon map, a dict from (i, j) to "." floor, "#" wall or " " outside. Tile (i, j)
           is the 2 m square centered at x = 2 i, y = 2 j (see TILE).

Wheel speeds are in rad/s within +-15.3, i.e. 1.5 m/s at the rim; larger values are clamped.
"""

from collections.abc import Mapping, Sequence
from math import atan2, cos, hypot, sin
from typing import NamedTuple

import numpy as np
from mujoco import MjData, MjModel

from plan_a_star import AStarPlanner, Tile

TILE = 2.0
"""m, side length of a dungeon tile"""

WHEEL_RADIUS = 0.098
"""m"""

TRACK = 0.4044
"""m, distance between the two drive wheels"""

def wheel_speeds(v, w):
    """Return the left and right wheel speeds (rad/s) for forward speed v (m/s) and turn rate w (rad/s)."""
    return (v - w * TRACK / 2) / WHEEL_RADIUS, (v + w * TRACK / 2) / WHEEL_RADIUS



WorldPoint = tuple[float, float]
WheelSpeeds = tuple[float, float]


class Quaternion(NamedTuple):
    """Orientation in MuJoCo's (w, x, y, z) order."""

    w: float
    x: float
    y: float
    z: float

    @classmethod
    def from_sequence(cls, values: Sequence[float]) -> "Quaternion":
        """Convert MuJoCo's (w, x, y, z) orientation to a quaternion."""
        return cls(float(values[0]), float(values[1]), float(values[2]), float(values[3]))

    def yaw(self) -> float:
        """Return the heading angle in radians."""
        return atan2(
            2.0 * (self.w * self.z + self.x * self.y),
            1.0 - 2.0 * (self.y * self.y + self.z * self.z),
        )

LOOKAHEAD: float = 0.5  # m
CORNER_TOLERANCE: float = 0.15  # m
FINISH_TOLERANCE: float = 0.35  # m, inside the simulator's finish radius
CRUISE_SPEED: float = 1.15  # m/s
OBSTACLE_STOP_DISTANCE: float = 0.6  # m from the laser
CLEARANCE_TIME: float = 1.5  # s of travel beyond the stop distance
REALIGN_SPEED: float = 0.2  # m/s
MAX_TURN_RATE: float = 1.2  # rad/s
ALIGN_TOLERANCE: float = 0.12  # rad
REALIGN_THRESHOLD: float = 0.55  # rad


class Controller:
    def __init__(self, m: MjModel, d: MjData, tiles: Mapping[Tile, str]) -> None:
        self.laser = [d.sensor(f"robot-laser{i:02d}") for i in range(19)]

        start_position: WorldPoint = (
            float(d.site("start").xpos[0]),
            float(d.site("start").xpos[1]),
        )
        finish_position: WorldPoint = (
            float(d.site("finish").xpos[0]),
            float(d.site("finish").xpos[1]),
        )
        start: Tile = world_to_tile(start_position)

        finish: Tile = world_to_tile(finish_position)

        planner: AStarPlanner = AStarPlanner(tiles)

        route: list[Tile] = planner.planning(start, finish)

        self.waypoints: list[WorldPoint] = self._route_to_waypoints(route)

        self.target_index: int = 1
        self.aligning: bool = True
        self.started_driving = False

    def control(self, m: MjModel, d: MjData) -> WheelSpeeds:
        """Track the planned waypoints and return wheel speeds in rad/s.
        Uses pure pursuit. See: https://existentialrobotics.org/RobotProvingGrounds/algorithms/control/content/pure_pursuit

        Regarding the Algorithm steps in the website the relation is roughly:

        Website Step    | python function
        ---             | ---
        Steps 1-2       | `pursuit_target`
        Step 3          | `lateral_offset`
        Step 4          | `pursuit_curvature`
        Steps 5-6       | `_pursuit_wheel_speeds`

        """
        if self.target_index >= len(self.waypoints):
            return 0.0, 0.0

        # Use the seven beams within 30 degrees of straight ahead.
        ranges = np.array([sensor.data[0] for sensor in self.laser[6:13]])
        ranges[ranges == -1.0] = np.inf  # no hit within sensor range
        ahead = float(ranges.min())

        if not ahead > OBSTACLE_STOP_DISTANCE:
            return wheel_speeds(0.0, 0.0)

        base = d.body("robot-base_link")
        position: WorldPoint = (float(base.xpos[0]), float(base.xpos[1]))
        orientation: Quaternion = Quaternion.from_sequence(base.xquat)
        yaw: float = orientation.yaw()

        start, end = self.waypoints[self.target_index - 1:self.target_index + 1]
        distance: float = hypot(end[0] - position[0], end[1] - position[1])
        at_finish: bool = self.target_index == len(self.waypoints) - 1
        tolerance: float = FINISH_TOLERANCE if at_finish else CORNER_TOLERANCE
        if distance <= tolerance or self._entered_next_segment(position, start, end, distance):
            self.target_index += 1
            if at_finish:
                return 0.0, 0.0
            self.aligning = True
            start, end = self.waypoints[self.target_index - 1:self.target_index + 1]
            distance = hypot(end[0] - position[0], end[1] - position[1])

        target = pursuit_target(
            position, start, end, LOOKAHEAD, self.waypoints[self.target_index + 1:]
        )
        offset: WorldPoint = (target[0] - position[0], target[1] - position[1])
        lateral: float = lateral_offset(offset, yaw)
        curvature: float = pursuit_curvature(offset, lateral)
        speed = min(CRUISE_SPEED, 0.8 * distance, (ahead - OBSTACLE_STOP_DISTANCE) / CLEARANCE_TIME)
        return self._pursuit_wheel_speeds(offset, yaw, speed, curvature)

    def _entered_next_segment(
        self, position: WorldPoint, start: WorldPoint, corner: WorldPoint, distance: float
    ) -> bool:
        """Recognize a rounded corner even if the robot misses the waypoint tolerance."""
        next_index = self.target_index + 1
        if next_index >= len(self.waypoints) or distance > LOOKAHEAD:
            return False

        incoming = pursuit_target(position, start, corner, 0.0)
        outgoing = pursuit_target(position, corner, self.waypoints[next_index], 0.0)
        x, y = position
        return hypot(x - outgoing[0], y - outgoing[1]) < hypot(x - incoming[0], y - incoming[1])

    def _pursuit_wheel_speeds(
        self, offset: WorldPoint, yaw: float, speed: float, curvature: float
    ) -> WheelSpeeds:
        """Steps 5–6. Return wheel commands for this simulation step."""
        angle: float = atan2(offset[1], offset[0]) - yaw
        heading_error: float = atan2(sin(angle), cos(angle))
        threshold: float = ALIGN_TOLERANCE if self.aligning else REALIGN_THRESHOLD
        self.aligning = abs(heading_error) > threshold
        if self.aligning:
            forward = min(speed, REALIGN_SPEED) if self.started_driving else 0.0
            return wheel_speeds(forward, self._bounded_turn_rate(2.0 * heading_error))

        self.started_driving = True
        return wheel_speeds(speed, self._bounded_turn_rate(speed * curvature))

    @staticmethod
    def _bounded_turn_rate(rate: float) -> float:
        return max(-MAX_TURN_RATE, min(MAX_TURN_RATE, rate))

    @staticmethod
    def _route_to_waypoints(route: Sequence[Tile]) -> list[WorldPoint]:
        """Keep the route endpoints and turns, expressed in meters."""
        if not route:
            return []

        waypoint_tiles: list[Tile] = [route[0]]
        previous_direction: tuple[int, int] | None = None
        for start, end in zip(route, route[1:]):
            direction: tuple[int, int] = (end[0] - start[0], end[1] - start[1])
            if abs(direction[0]) + abs(direction[1]) != 1:
                raise ValueError("Route steps must join cardinally adjacent tiles.")
            if previous_direction is not None and direction != previous_direction:
                waypoint_tiles.append(start)
            previous_direction = direction

        if len(route) > 1:
            waypoint_tiles.append(route[-1])

        return [(i * TILE, j * TILE) for i, j in waypoint_tiles]


# Pure-pursuit geometry adapted from A4/python/pure_pursuit_driver.py.
def pursuit_target(
    position: WorldPoint,
    start: WorldPoint,
    end: WorldPoint,
    lookahead: float,
    following: Sequence[WorldPoint] = (),
) -> WorldPoint:
    """Project onto the current segment, then advance by lookahead along the route."""
    dx: float = end[0] - start[0]
    dy: float = end[1] - start[1]
    length: float = hypot(dx, dy)
    remaining = lookahead
    if length >= 1e-9:
        projection = ((position[0] - start[0]) * dx + (position[1] - start[1]) * dy) / length
        progress = max(0.0, min(length, projection))
        if progress + remaining <= length:
            fraction = (progress + remaining) / length
            return start[0] + fraction * dx, start[1] + fraction * dy
        remaining -= length - progress

    for next_end in following:
        dx, dy = next_end[0] - end[0], next_end[1] - end[1]
        length = hypot(dx, dy)
        if length >= 1e-9 and remaining <= length:
            fraction = remaining / length
            return end[0] + fraction * dx, end[1] + fraction * dy
        remaining -= length
        end = next_end
    return end


def lateral_offset(offset: WorldPoint, yaw: float) -> float:
    """Step 3. Measure the target's sideways offset, positive to the left."""
    dx, dy = offset
    return -sin(yaw) * dx + cos(yaw) * dy


def pursuit_curvature(offset: WorldPoint, lateral: float) -> float:
    """Step 4. Return signed curvature in inverse meters."""
    dx, dy = offset
    distance_squared: float = dx * dx + dy * dy
    return 2.0 * lateral / max(distance_squared, 1e-9)


def world_to_tile(position: WorldPoint) -> Tile:
    x, y = position
    return round(x / TILE), round(y / TILE)
