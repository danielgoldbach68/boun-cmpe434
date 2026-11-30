"""Rolling metric costmap built from dungeon tiles and robot rangefinders."""

from collections.abc import Mapping, Sequence
from math import ceil, hypot

import numpy as np

from controller import TILE
from plan_a_star import AStarPlanner, Tile

Point = tuple[float, float]
RESOLUTION = 0.125  # m
WINDOW_RADIUS = 2 * TILE  # m on either side of the robot
CLEARANCE = 0.40  # m, circular approximation of the base with a margin
HIT_CLEARANCE = 0.50  # m, extra margin for widely spaced beams
SCAN_PERIOD = 0.10  # simulation seconds
HIT_MEMORY = 0.35  # simulation seconds
PATH_LOOKAHEAD = 1.0  # m


class LocalCostmap:
    def __init__(self, tiles: Mapping[Tile, str], position: Point, hits: Sequence[Point]):
        self.center = self.cell(position)
        radius = round(WINDOW_RADIUS / RESOLUTION)
        self.lower = self.center[0] - radius, self.center[1] - radius
        self.width = 2 * radius + 1
        x = (self.lower[0] + np.arange(self.width))[:, None] * RESOLUTION
        y = (self.lower[1] + np.arange(self.width))[None, :] * RESOLUTION
        self.blocked = np.zeros((self.width, self.width), dtype=bool)

        # Inflate the actual square tile boundaries, including outside the dungeon.
        tile_radius = ceil((WINDOW_RADIUS + CLEARANCE) / TILE) + 1
        tx, ty = (round(coordinate / TILE) for coordinate in position)
        for i in range(tx - tile_radius, tx + tile_radius + 1):
            for j in range(ty - tile_radius, ty + tile_radius + 1):
                if tiles.get((i, j)) == ".":
                    continue
                dx = np.maximum(np.abs(x - i * TILE) - TILE / 2, 0)
                dy = np.maximum(np.abs(y - j * TILE) - TILE / 2, 0)
                self.blocked |= dx * dx + dy * dy <= CLEARANCE**2

        for hx, hy in hits:
            self.blocked |= (x - hx)**2 + (y - hy)**2 <= HIT_CLEARANCE**2

    @staticmethod
    def cell(point: Point) -> Tile:
        return round(point[0] / RESOLUTION), round(point[1] / RESOLUTION)

    @staticmethod
    def point(cell: Tile) -> Point:
        return cell[0] * RESOLUTION, cell[1] * RESOLUTION

    def is_free(self, point: Point) -> bool:
        i, j = self.cell(point)
        x, y = i - self.lower[0], j - self.lower[1]
        return 0 <= x < self.width and 0 <= y < self.width and not self.blocked[x, y]

    def segment_clear(self, start: Point, end: Point) -> bool:
        dx, dy = end[0] - start[0], end[1] - start[1]
        steps = max(1, ceil(hypot(dx, dy) / (RESOLUTION / 2)))
        return all(
            self.is_free((start[0] + dx * step / steps, start[1] + dy * step / steps))
            for step in range(steps + 1)
        )

    def path_clear(self, position: Point, waypoints: Sequence[Point], distance: float) -> bool:
        for point in waypoints:
            dx, dy = point[0] - position[0], point[1] - position[1]
            length = hypot(dx, dy)
            fraction = min(1.0, distance / length) if length else 1.0
            end = position[0] + dx * fraction, position[1] + dy * fraction
            if not self.segment_clear(position, end):
                return False
            if length >= distance:
                break
            position = point
            distance -= length
        return True

    def detour(
        self, position: Point, route: Sequence[Point], target_index: int
    ) -> tuple[list[Point], int] | None:
        """Return a local path and the index of the global waypoint after rejoining."""
        if not self.is_free(position):
            return None

        candidates = []
        # Follow the ordered global path, stopping at the first exit from the window.
        for index in range(target_index, len(route)):
            start, end = route[index - 1], route[index]
            dx, dy = end[0] - start[0], end[1] - start[1]
            length = hypot(dx, dy)
            if not length:
                continue
            fraction = 0.0
            if index == target_index:
                fraction = max(0.0, min(1.0, (
                    (position[0] - start[0]) * dx + (position[1] - start[1]) * dy
                ) / length**2))
            samples = max(1, ceil(length * (1 - fraction) / 0.5))
            for sample in range(1, samples + 1):
                progress = fraction + (1 - fraction) * sample / samples
                point = end if sample == samples else (
                    start[0] + progress * dx, start[1] + progress * dy
                )
                cell = self.cell(point)
                if max(abs(a - b) for a, b in zip(cell, self.center)) >= self.width // 2 - 2:
                    break
                resume = index + (sample == samples)
                if hypot(point[0] - position[0], point[1] - position[1]) >= 0.5 and (
                    self.path_clear(point, route[resume:], PATH_LOOKAHEAD)
                    if resume < len(route) else self.is_free(point)
                ):
                    candidates.append((point, resume))
            else:
                continue
            break

        if not candidates:
            return None

        free = {
            (x + self.lower[0], y + self.lower[1]): "."
            for x, y in zip(*np.nonzero(~self.blocked))
        }
        planner = AStarPlanner(free)
        for goal, resume in reversed(candidates):
            cells = planner.planning(self.cell(position), self.cell(goal))
            if not cells:
                continue
            points = [position, *(self.point(cell) for cell in cells[1:-1]), goal]
            # Skip intermediate cells only when the straight segment stays clear.
            path = [position]
            index = 0
            while index < len(points) - 1:
                for next_index in range(len(points) - 1, index, -1):
                    if self.segment_clear(points[index], points[next_index]):
                        break
                else:
                    break
                path.append(points[next_index])
                index = next_index
            if index == len(points) - 1:
                return path, resume
        return None
