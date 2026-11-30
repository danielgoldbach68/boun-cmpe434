from collections import deque
from collections.abc import Mapping, Sequence
from math import atan2, cos, hypot, isfinite, sin
from typing import NamedTuple

from mujoco import MjData, MjModel

from local_avoidance import (
    HIT_MEMORY, PATH_LOOKAHEAD, SCAN_PERIOD, LocalCostmap,
)
from plan_a_star import AStarPlanner, Tile

WorldPoint = tuple[float, float]
WheelSpeeds = tuple[float, float]


TILE = 2.0
"""m, side length of a dungeon tile"""

WHEEL_RADIUS = 0.098
"""m"""

TRACK = 0.4044
"""m, distance between the two drive wheels"""


def wheel_speeds(v: float, w: float) -> WheelSpeeds:
    """Return the left and right wheel speeds (rad/s) for forward speed v (m/s) and turn rate w (rad/s)."""
    return (v - w * TRACK / 2) / WHEEL_RADIUS, (v + w * TRACK / 2) / WHEEL_RADIUS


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
LOOKAHEAD_TIME: float = 1.25  # s
CORNER_TOLERANCE: float = 0.15  # m
FINISH_TOLERANCE: float = 0.35  # m, inside the simulator's finish radius
BASELINE_SPEED: float = 0.4  # m/s
CRUISE_SPEED: float = 0.8  # m/s
MAX_TURN_RATE: float = 1.2  # rad/s
ALIGN_TOLERANCE: float = 0.12  # rad
REALIGN_THRESHOLD: float = 0.55  # rad
STOP_SPEED: float = 0.04  # m/s
STOP_TURN_RATE: float = 0.08  # rad/s
APPROACH_GAIN: float = 0.8  # 1/s
SLOW_ZONE: float = 2.0  # m from either end of a straight
STRAIGHT_SPEED_GAIN: float = 0.2  # 1/s
LOCAL_TOLERANCE: float = 0.08  # m
LOCAL_CRUISE_SPEED: float = 0.6  # m/s
MOTION_CHECK_TIME: float = 0.5  # s


class Controller:
    def __init__(self, m: MjModel, d: MjData, tiles: Mapping[Tile, str]) -> None:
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

        self.global_waypoints: list[WorldPoint] = self._route_to_waypoints(route)
        self.waypoints = self.global_waypoints
        self.global_index = 1
        self.resume_index: int | None = None
        self.tiles = tiles
        self.laser = [
            (d.sensor(f"robot-laser{i:02d}"), d.site(f"robot-laser{i:02d}"))
            for i in range(19)
        ]
        self.recent_hits: deque[tuple[float, list[WorldPoint]]] = deque()
        self.costmap: LocalCostmap | None = None
        self.next_scan = 0.0
        self.waiting = False

        self.target_index: int = 1
        self.aligning: bool = True
        self.braking: bool = False
        self.cruise_speed = CRUISE_SPEED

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
        base = d.body("robot-base_link")
        position: WorldPoint = (float(base.xpos[0]), float(base.xpos[1]))
        orientation: Quaternion = Quaternion.from_sequence(base.xquat)
        yaw: float = orientation.yaw()

        if d.time >= self.next_scan:
            self._update_local_plan(float(d.time), position)
        if self.waiting or self.target_index >= len(self.waypoints):
            return 0.0, 0.0

        end: WorldPoint = self.waypoints[self.target_index]
        distance: float = hypot(end[0] - position[0], end[1] - position[1])
        at_finish: bool = self.target_index == len(self.waypoints) - 1
        if self.resume_index is not None:
            if distance <= LOCAL_TOLERANCE:
                self.target_index += 1
                self.aligning = True
                return 0.0, 0.0
        else:
            tolerance = FINISH_TOLERANCE if at_finish else CORNER_TOLERANCE
            if self.braking or distance <= tolerance:
                self.braking = True
                if hypot(*base.cvel[3:5]) <= STOP_SPEED and abs(base.cvel[2]) <= STOP_TURN_RATE:
                    self.target_index += 1
                    self.global_index = self.target_index
                    self.aligning = True
                    self.braking = False
                return 0.0, 0.0

        start: WorldPoint = self.waypoints[self.target_index - 1]
        # Accelerate only in the middle of a straight, after the base has settled
        # into its new heading and with enough distance left to slow down.
        distance_from_start = hypot(position[0] - start[0], position[1] - start[1])
        straight_distance = max(0.0, min(distance_from_start, distance) - SLOW_ZONE)
        speed = min(
            self.cruise_speed,
            BASELINE_SPEED + STRAIGHT_SPEED_GAIN * straight_distance,
            APPROACH_GAIN * distance,
        )
        if self.resume_index is not None:
            speed = min(self.cruise_speed, LOCAL_CRUISE_SPEED, APPROACH_GAIN * distance)
            lookahead = LOOKAHEAD
        else:
            lookahead = max(LOOKAHEAD, LOOKAHEAD_TIME * speed)
        target: WorldPoint = pursuit_target(position, start, end, lookahead)
        offset: WorldPoint = (target[0] - position[0], target[1] - position[1])
        lateral: float = lateral_offset(offset, yaw)
        curvature: float = pursuit_curvature(offset, lateral)
        speeds = self._pursuit_wheel_speeds(offset, yaw, speed, curvature)
        if self._motion_clear(position, yaw, speeds):
            return speeds
        # The arc can clip an obstacle even when the straight segment is clear.
        # Align in place before attempting to drive along the segment again.
        self.aligning = True
        heading_error = atan2(lateral, cos(yaw) * offset[0] + sin(yaw) * offset[1])
        return wheel_speeds(0.0, self._bounded_turn_rate(3.0 * heading_error))

    def _update_local_plan(self, time: float, position: WorldPoint) -> None:
        self.next_scan = time + SCAN_PERIOD
        hits = []
        for sensor, site in self.laser:
            distance = float(sensor.data[0])
            if isfinite(distance) and 0 <= distance < 10:
                # MuJoCo rangefinders point along the site's world-frame +z axis.
                hits.append((
                    float(site.xpos[0] + distance * site.xmat[2]),
                    float(site.xpos[1] + distance * site.xmat[5]),
                ))
        self.recent_hits.append((time, hits))
        while time - self.recent_hits[0][0] > HIT_MEMORY:
            self.recent_hits.popleft()
        self.costmap = costmap = LocalCostmap(
            self.tiles, position, [hit for _, scan in self.recent_hits for hit in scan]
        )

        if self.resume_index is not None:
            suffix = self.global_waypoints[self.resume_index:]
            rejoin_clear = costmap.is_free(self.waypoints[-1]) and costmap.path_clear(
                self.waypoints[-1], suffix, PATH_LOOKAHEAD
            )
            if rejoin_clear and self.target_index >= len(self.waypoints):
                if costmap.path_clear(position, suffix, PATH_LOOKAHEAD):
                    self.global_index = self.resume_index
                    self.resume_index = None
                    self.waypoints = self.global_waypoints
                    self.target_index = self.global_index
                    self.braking = False
                    self.aligning = True
                    self.waiting = False
                    return
            elif rejoin_clear and costmap.path_clear(
                position, self.waypoints[self.target_index:], PATH_LOOKAHEAD
            ):
                self.waiting = False
                return
        elif costmap.path_clear(
            position, self.global_waypoints[self.global_index:], PATH_LOOKAHEAD
        ):
            self.waiting = False
            return

        detour = costmap.detour(position, self.global_waypoints, self.global_index)
        self.waiting = detour is None
        if detour is not None:
            self.waypoints, self.resume_index = detour
            self.target_index = 1
            self.braking = False
            self.aligning = True

    def _motion_clear(
        self, position: WorldPoint, yaw: float, speeds: WheelSpeeds
    ) -> bool:
        if self.costmap is None:
            return False
        left, right = speeds
        velocity = (left + right) * WHEEL_RADIUS / 2
        turn_rate = (right - left) * WHEEL_RADIUS / TRACK
        if abs(velocity) < 1e-6:
            return True  # Turning in place uses the same circular footprint.
        for step in range(1, 7):
            t = MOTION_CHECK_TIME * step / 6
            if abs(turn_rate) < 1e-6:
                dx, dy = velocity * t * cos(yaw), velocity * t * sin(yaw)
            else:
                radius = velocity / turn_rate
                heading = yaw + turn_rate * t
                dx = radius * (sin(heading) - sin(yaw))
                dy = radius * (cos(yaw) - cos(heading))
            if not self.costmap.is_free((position[0] + dx, position[1] + dy)):
                return False
        return True

    def _pursuit_wheel_speeds(
        self, offset: WorldPoint, yaw: float, speed: float, curvature: float
    ) -> WheelSpeeds:
        """Steps 5–6. Return wheel commands for this simulation step."""
        angle: float = atan2(offset[1], offset[0]) - yaw
        heading_error: float = atan2(sin(angle), cos(angle))
        threshold: float = ALIGN_TOLERANCE if self.aligning else REALIGN_THRESHOLD
        self.aligning = abs(heading_error) > threshold
        if self.aligning:
            return wheel_speeds(0.0, self._bounded_turn_rate(2.0 * heading_error))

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
    position: WorldPoint, start: WorldPoint, end: WorldPoint, lookahead: float
) -> WorldPoint:
    """Steps 1–2. Project onto the segment and look ahead toward its endpoint."""
    dx: float = end[0] - start[0]
    dy: float = end[1] - start[1]
    length: float = hypot(dx, dy)
    if length < 1e-9:
        return end

    projection: float = (
        (position[0] - start[0]) * dx + (position[1] - start[1]) * dy
    ) / length
    progress: float = max(0.0, min(length, projection))
    # Keep lookahead on the current segment so the robot approaches the turn waypoint.
    fraction: float = min(length, progress + lookahead) / length
    return start[0] + fraction * dx, start[1] + fraction * dy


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
