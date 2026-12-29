"""2D arena map with obstacles, directional slope ramps, inflated costmap, and 2D LiDAR."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Tuple

import numpy as np


@dataclass
class RectObstacle:
    id: str
    x: float  # center x [m]
    y: float  # center y [m]
    w: float  # width along x [m]
    h: float  # height along y [m]
    height_m: float = 1.6  # for 3D visualization
    user_added: bool = False

    def to_dict(self) -> dict:
        return {
            "id": self.id,
            "x": round(self.x, 2),
            "y": round(self.y, 2),
            "w": round(self.w, 2),
            "h": round(self.h, 2),
            "height_m": round(self.height_m, 2),
            "user_added": self.user_added,
        }


@dataclass
class SlopeRamp:
    id: str
    x: float  # center x [m]
    y: float  # center y [m]
    w: float  # width along x [m]
    h: float  # height along y [m]
    grade_deg: float  # slope magnitude along direction vector [deg]
    dir_x: float = 1.0  # unit direction of uphill (+1, 0 = rising toward +X)
    dir_y: float = 0.0
    user_added: bool = False

    def to_dict(self) -> dict:
        return {
            "id": self.id,
            "x": round(self.x, 2),
            "y": round(self.y, 2),
            "w": round(self.w, 2),
            "h": round(self.h, 2),
            "grade_deg": round(self.grade_deg, 1),
            "dir_x": round(self.dir_x, 3),
            "dir_y": round(self.dir_y, 3),
            "user_added": self.user_added,
        }


@dataclass
class ArenaPreset:
    name: str
    label: str
    description: str
    width_m: float
    height_m: float
    start: Tuple[float, float, float]  # x, y, yaw_rad
    goal: Tuple[float, float]
    obstacles: List[RectObstacle] = field(default_factory=list)
    ramps: List[SlopeRamp] = field(default_factory=list)


def _build_presets() -> Dict[str, ArenaPreset]:
    return {
        "warehouse": ArenaPreset(
            name="warehouse",
            label="Smart Warehouse",
            description="Storage aisles with loading bay uphill & return downhill ramps",
            width_m=40.0,
            height_m=24.0,
            start=(3.0, 4.5, 0.0),
            goal=(36.5, 19.5),
            obstacles=[
                RectObstacle("rack_1", 11.0, 7.5, 2.2, 7.0, 2.2),
                RectObstacle("rack_2", 19.5, 15.8, 2.2, 7.2, 2.2),
                RectObstacle("rack_3", 28.0, 8.2, 2.2, 7.6, 2.2),
                RectObstacle("pillar_1", 19.5, 4.2, 1.8, 1.8, 2.8),
                RectObstacle("pillar_2", 31.5, 17.5, 2.0, 2.0, 2.0),
            ],
            ramps=[
                SlopeRamp("ramp_up_1", 15.2, 14.5, 5.2, 4.8, 9.5, 1.0, 0.0),
                SlopeRamp("ramp_dn_1", 23.8, 14.5, 5.2, 4.8, -9.0, 1.0, 0.0),
                SlopeRamp("ramp_up_2", 32.0, 11.5, 4.5, 4.2, 7.5, 0.0, 1.0),
            ],
        ),
        "grade_test": ArenaPreset(
            name="grade_test",
            label="Traction & Regen Hill",
            description="Alternating steep climbs and descents to showcase PMSM regen braking",
            width_m=40.0,
            height_m=24.0,
            start=(3.0, 12.0, 0.0),
            goal=(37.0, 12.0),
            obstacles=[
                RectObstacle("div_1", 13.5, 4.5, 2.0, 5.0, 1.6),
                RectObstacle("div_2", 26.5, 19.5, 2.0, 5.0, 1.6),
                RectObstacle("chicane", 20.0, 15.2, 2.6, 2.2, 1.4),
            ],
            ramps=[
                SlopeRamp("hill_up_1", 9.0, 12.0, 6.2, 6.0, 11.5, 1.0, 0.0),
                SlopeRamp("hill_dn_1", 16.0, 12.0, 6.2, 6.0, -11.5, 1.0, 0.0),
                SlopeRamp("hill_up_2", 24.5, 12.0, 6.0, 6.0, 10.0, 1.0, 0.0),
                SlopeRamp("hill_dn_2", 31.5, 12.0, 6.0, 6.0, -10.0, 1.0, 0.0),
            ],
        ),
        "slalom": ArenaPreset(
            name="slalom",
            label="Dynamic Slalom",
            description="Tight obstacle weaving with cross-slope zones for MPC testing",
            width_m=40.0,
            height_m=24.0,
            start=(3.0, 12.0, 0.0),
            goal=(36.8, 12.0),
            obstacles=[
                RectObstacle("blk_1", 9.5, 8.2, 2.0, 7.6, 1.8),
                RectObstacle("blk_2", 15.8, 15.8, 2.0, 7.8, 1.8),
                RectObstacle("blk_3", 22.0, 8.2, 2.0, 7.6, 1.8),
                RectObstacle("blk_4", 28.2, 15.8, 2.0, 7.8, 1.8),
            ],
            ramps=[
                SlopeRamp("sl_up", 12.6, 12.0, 3.8, 14.0, 8.0, 1.0, 0.0),
                SlopeRamp("sl_dn", 25.1, 12.0, 3.8, 14.0, -8.5, 1.0, 0.0),
            ],
        ),
    }


PRESETS = _build_presets()


class ArenaMap:
    def __init__(self, preset_name: str = "warehouse", resolution: float = 0.5) -> None:
        self.resolution = resolution
        self.width_m = 40.0
        self.height_m = 24.0
        self.cols = int(round(self.width_m / self.resolution))
        self.rows = int(round(self.height_m / self.resolution))
        self.preset_name = preset_name
        self.start: Tuple[float, float, float] = (3.0, 4.5, 0.0)
        self.goal: Tuple[float, float] = (36.5, 19.5)
        self.obstacles: List[RectObstacle] = []
        self.ramps: List[SlopeRamp] = []
        self.occ_grid = np.zeros((self.rows, self.cols), dtype=np.uint8)
        self.inflated_grid = np.zeros((self.rows, self.cols), dtype=np.uint8)
        self.dist_cost = np.zeros((self.rows, self.cols), dtype=np.float32)
        self._user_counter = 1
        self.load_preset(preset_name)

    def load_preset(self, preset_name: str) -> None:
        key = preset_name if preset_name in PRESETS else "warehouse"
        p = PRESETS[key]
        self.preset_name = key
        self.width_m = p.width_m
        self.height_m = p.height_m
        self.cols = int(round(self.width_m / self.resolution))
        self.rows = int(round(self.height_m / self.resolution))
        self.start = p.start
        self.goal = p.goal
        self.obstacles = [RectObstacle(**o.__dict__) for o in p.obstacles]
        self.ramps = [SlopeRamp(**r.__dict__) for r in p.ramps]
        self.rebuild_grids()

    def add_obstacle(self, x: float, y: float, w: float = 2.2, h: float = 2.2) -> RectObstacle:
        obs = RectObstacle(
            id=f"user_obs_{self._user_counter}",
            x=max(1.2, min(self.width_m - 1.2, x)),
            y=max(1.2, min(self.height_m - 1.2, y)),
            w=max(0.8, min(8.0, w)),
            h=max(0.8, min(8.0, h)),
            height_m=1.6,
            user_added=True,
        )
        self._user_counter += 1
        self.obstacles.append(obs)
        self.rebuild_grids()
        return obs

    def add_ramp(self, x: float, y: float, grade_deg: float = 9.0, w: float = 4.8, h: float = 4.4) -> SlopeRamp:
        ramp = SlopeRamp(
            id=f"user_ramp_{self._user_counter}",
            x=max(2.0, min(self.width_m - 2.0, x)),
            y=max(2.0, min(self.height_m - 2.0, y)),
            w=max(2.0, min(10.0, w)),
            h=max(2.0, min(10.0, h)),
            grade_deg=max(-15.0, min(15.0, grade_deg)),
            dir_x=1.0,
            dir_y=0.0,
            user_added=True,
        )
        self._user_counter += 1
        self.ramps.append(ramp)
        return ramp

    def erase_near(self, x: float, y: float, radius: float = 2.0) -> bool:
        removed = False
        new_obs = [
            o for o in self.obstacles
            if not (abs(o.x - x) <= o.w * 0.5 + radius * 0.5 and abs(o.y - y) <= o.h * 0.5 + radius * 0.5)
        ]
        if len(new_obs) != len(self.obstacles):
            self.obstacles = new_obs
            removed = True

        new_ramps = [
            r for r in self.ramps
            if not (abs(r.x - x) <= r.w * 0.5 + radius * 0.4 and abs(r.y - y) <= r.h * 0.5 + radius * 0.4)
        ]
        if len(new_ramps) != len(self.ramps):
            self.ramps = new_ramps
            removed = True

        if removed:
            self.rebuild_grids()
        return removed

    def clear_user_edits(self) -> None:
        self.load_preset(self.preset_name)

    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        col = int(math.floor(x / self.resolution))
        row = int(math.floor(y / self.resolution))
        col = max(0, min(self.cols - 1, col))
        row = max(0, min(self.rows - 1, row))
        return row, col

    def grid_to_world(self, row: int, col: int) -> Tuple[float, float]:
        return (col + 0.5) * self.resolution, (row + 0.5) * self.resolution

    def rebuild_grids(self, inflation_m: float = 0.8) -> None:
        occ = np.zeros((self.rows, self.cols), dtype=np.uint8)
        # Arena perimeter walls (1 cell)
        occ[0, :] = 1
        occ[-1, :] = 1
        occ[:, 0] = 1
        occ[:, -1] = 1

        for o in self.obstacles:
            c0 = max(0, int(math.floor((o.x - o.w * 0.5) / self.resolution)))
            c1 = min(self.cols, int(math.ceil((o.x + o.w * 0.5) / self.resolution)))
            r0 = max(0, int(math.floor((o.y - o.h * 0.5) / self.resolution)))
            r1 = min(self.rows, int(math.ceil((o.y + o.h * 0.5) / self.resolution)))
            occ[r0:r1, c0:c1] = 1

        self.occ_grid = occ

        # Inflate obstacles for A* collision safety + compute soft clearance cost
        inf_cells = max(1, int(math.ceil(inflation_m / self.resolution)))
        soft_cells = inf_cells + 3
        obs_idx = np.argwhere(occ == 1)

        inflated = occ.copy()
        cost = np.zeros((self.rows, self.cols), dtype=np.float32)

        if obs_idx.size > 0:
            rr, cc = np.mgrid[0 : self.rows, 0 : self.cols]
            # Fast bounding-box dilation for small 48x80 grid
            min_dist = np.full((self.rows, self.cols), 999.0, dtype=np.float32)
            for r_o, c_o in obs_idx:
                r0 = max(0, r_o - soft_cells)
                r1 = min(self.rows, r_o + soft_cells + 1)
                c0 = max(0, c_o - soft_cells)
                c1 = min(self.cols, c_o + soft_cells + 1)
                d = np.hypot(rr[r0:r1, c0:c1] - r_o, cc[r0:r1, c0:c1] - c_o)
                np.minimum(min_dist[r0:r1, c0:c1], d, out=min_dist[r0:r1, c0:c1])

            inflated[min_dist <= inf_cells] = 1
            soft_mask = (min_dist > inf_cells) & (min_dist <= soft_cells)
            cost[soft_mask] = 2.8 * (1.0 - (min_dist[soft_mask] - inf_cells) / max(1.0, soft_cells - inf_cells))

        self.inflated_grid = inflated
        self.dist_cost = cost

    def is_occupied(self, x: float, y: float, margin_m: float = 0.0) -> bool:
        if x < margin_m or x > self.width_m - margin_m or y < margin_m or y > self.height_m - margin_m:
            return True
        for o in self.obstacles:
            if abs(x - o.x) <= o.w * 0.5 + margin_m and abs(y - o.y) <= o.h * 0.5 + margin_m:
                return True
        return False

    def grade_at(self, x: float, y: float, yaw: float) -> float:
        """Return effective longitudinal grade [deg] along vehicle heading."""
        hx, hy = math.cos(yaw), math.sin(yaw)
        total = 0.0
        for r in self.ramps:
            if abs(x - r.x) <= r.w * 0.5 and abs(y - r.y) <= r.h * 0.5:
                dot = hx * r.dir_x + hy * r.dir_y
                total += r.grade_deg * dot
        return max(-16.0, min(16.0, total))

    def scan_lidar(
        self,
        x: float,
        y: float,
        yaw: float,
        num_rays: int = 36,
        max_range: float = 11.0,
    ) -> Tuple[List[float], List[List[float]]]:
        """Vectorized 2D LiDAR raycasting returning (ranges, hit_points_world)."""
        angles = yaw + np.linspace(0.0, 2.0 * math.pi, num_rays, endpoint=False)
        steps = np.arange(0.25, max_range + 0.1, 0.25)
        cos_a = np.cos(angles)[:, None]
        sin_a = np.sin(angles)[:, None]
        px = x + cos_a * steps[None, :]
        py = y + sin_a * steps[None, :]

        # Check grid bounds & occupancy
        cols = np.clip((px / self.resolution).astype(np.int32), 0, self.cols - 1)
        rows = np.clip((py / self.resolution).astype(np.int32), 0, self.rows - 1)
        out_of_bounds = (px <= 0.0) | (px >= self.width_m) | (py <= 0.0) | (py >= self.height_m)
        hit_mask = out_of_bounds | (self.occ_grid[rows, cols] == 1)

        ranges: List[float] = []
        points: List[List[float]] = []
        for i in range(num_rays):
            hits = np.flatnonzero(hit_mask[i])
            if hits.size > 0:
                idx = int(hits[0])
                r = float(steps[idx])
                ranges.append(round(r, 2))
                points.append([round(float(px[i, idx]), 2), round(float(py[i, idx]), 2)])
            else:
                ranges.append(round(float(max_range), 2))
                points.append([round(float(px[i, -1]), 2), round(float(py[i, -1]), 2)])
        return ranges, points

    def to_dict(self) -> dict:
        return {
            "preset_name": self.preset_name,
            "width_m": self.width_m,
            "height_m": self.height_m,
            "resolution": self.resolution,
            "start": [round(self.start[0], 2), round(self.start[1], 2), round(self.start[2], 3)],
            "goal": [round(self.goal[0], 2), round(self.goal[1], 2)],
            "obstacles": [o.to_dict() for o in self.obstacles],
            "ramps": [r.to_dict() for r in self.ramps],
        }
