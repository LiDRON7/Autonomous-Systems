"""Rolling occupancy grid built from forward depth points."""

import math
from dataclasses import dataclass, field

import numpy as np

Cell = tuple[int, int]
Point = tuple[float, float]


@dataclass
class RollingGrid:
    resolution: float = 0.5
    size_m: float = 30.0
    inflation_m: float = 1.0
    expiry_s: float = 2.0
    max_observations: int = 5000
    # Points a cell needs in one frame to count. A stray stereo match is a single point; a real surface gives many.
    min_points: int = 1
    occupied: dict[Cell, float] = field(default_factory=dict)
    observations: dict[Point, float] = field(default_factory=dict)

    @property
    def width(self) -> int:
        return max(3, math.ceil(self.size_m / self.resolution))

    def to_cell(self, point: Point, origin: Point) -> Cell:
        return (
            math.floor((point[0] - origin[0]) / self.resolution),
            math.floor((point[1] - origin[1]) / self.resolution),
        )

    def to_world(self, cell: Cell, origin: Point) -> Point:
        return (
            origin[0] + (cell[0] + 0.5) * self.resolution,
            origin[1] + (cell[1] + 0.5) * self.resolution,
        )

    def origin_around(self, center: Point) -> Point:
        # Snapped to whole cells: a free-floating origin shifted every cell a little each tick, so the same obstacle
        # fell in different cells and a path planned on one tick could cross an occupied cell on the next.
        half = self.width * self.resolution / 2.0
        return (
            math.floor((center[0] - half) / self.resolution) * self.resolution,
            math.floor((center[1] - half) / self.resolution) * self.resolution,
        )

    def observe(self, points: list[Point], origin: Point, now_s: float) -> None:
        if len(points):
            new = np.asarray(points, dtype=float).reshape((-1, 2))
            new = new[np.isfinite(new).all(axis=1)]
            # One measured point per cell from each frame, kept as measured: rounding can move an obstacle into
            # another cell as the origin shifts. A Pi frame of 4 700 points went over the cap every time and was
            # thinned to this anyway, one point at a time in Python, 15 ms a frame.
            cells = np.floor((new - origin) / self.resolution).astype(np.int64)
            # One int key per cell: np.unique over rows sorted them as raw bytes, 4 ms a frame on the Pi.
            _, first, counts = np.unique(cells[:, 0] * (1 << 32) + cells[:, 1], return_index=True, return_counts=True)
            first = first[counts >= self.min_points]
            self.observations.update(dict.fromkeys(map(tuple, new[first].tolist()), now_s))
        self.expire(now_s)
        if len(self.observations) > self.max_observations:
            # One frame shares a stamp, so a plain cut drops whatever comes late
            # in scan order. Thin per cell first so no obstacle cell disappears.
            per_cell = {}
            for point, stamp in sorted(self.observations.items(), key=lambda item: item[1]):
                per_cell[self.to_cell(point, origin)] = point, stamp
            newest = sorted(per_cell.values(), key=lambda item: item[1], reverse=True)
            self.observations = dict(newest[:self.max_observations])
        # Inflate each cell once, not each point: per point it was 5000 x 81 steps 25 times a second
        # and starved the Pi's mission loop down to 4 Hz in flight (2026-11-20 log).
        radius = math.ceil(self.inflation_m / self.resolution)
        kernel = [
            (dx, dy)
            for dx in range(-radius, radius + 1)
            for dy in range(-radius, radius + 1)
            if math.hypot(dx, dy) * self.resolution <= self.inflation_m
        ]
        width = self.width
        # Newest stamp per cell on a padded array, then the margin as a max filter: one numpy op per kernel offset.
        stamps = np.full((width + 2 * radius, width + 2 * radius), -np.inf)
        if self.observations:
            # Same floor as to_cell, for every point at once: the per-point Python loop cost the Pi ~10 ms a tick.
            points = np.array(list(self.observations), dtype=float)
            cells = np.floor((points - origin) / self.resolution).astype(np.int64) + radius
            inside = ((cells >= 0) & (cells < width + 2 * radius)).all(axis=1)
            seen = np.fromiter(self.observations.values(), float, len(self.observations))
            np.maximum.at(stamps, (cells[inside, 0], cells[inside, 1]), seen[inside])
        inflated = np.full((width, width), -np.inf)
        for dx, dy in kernel:
            np.maximum(inflated, stamps[radius - dx:radius - dx + width, radius - dy:radius - dy + width], out=inflated)
        xs, ys = np.nonzero(inflated > -np.inf)
        self.occupied = dict(zip(zip(xs.tolist(), ys.tolist()), inflated[xs, ys].tolist()))

    def expire(self, now_s: float) -> None:
        self.observations = {
            point: stamp
            for point, stamp in self.observations.items()
            if now_s - stamp <= self.expiry_s
        }
        self.occupied = {
            cell: stamp for cell, stamp in self.occupied.items() if now_s - stamp <= self.expiry_s
        }

    def in_bounds(self, cell: Cell) -> bool:
        return 0 <= cell[0] < self.width and 0 <= cell[1] < self.width
