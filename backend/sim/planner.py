"""A* global planner with path smoothing + PID and Eco-MPC local controllers."""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

from .config import AMRConfig
from .dynamics import VehicleState, wrap_angle
from .lidar_map import ArenaMap


@dataclass
class ControlCommand:
    accel_cmd_mps2: float
    yaw_rate_cmd_rps: float
    target_speed_mps: float
    tracking_error_m: float
    controller_mode: str


def _nearest_free_cell(grid, row: int, col: int, max_radius: int = 8) -> Tuple[int, int]:
    rows, cols = grid.shape
    if grid[row, col] == 0:
        return row, col
    best = (row, col)
    best_d = 1e9
    for dr in range(-max_radius, max_radius + 1):
        for dc in range(-max_radius, max_radius + 1):
            rr, cc = row + dr, col + dc
            if 0 <= rr < rows and 0 <= cc < cols and grid[rr, cc] == 0:
                d = dr * dr + dc * dc
                if d < best_d:
                    best_d = d
                    best = (rr, cc)
    return best


def _line_is_clear(grid, p0: Tuple[float, float], p1: Tuple[float, float], res: float) -> bool:
    dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    steps = max(2, int(dist / (res * 0.45)))
    rows, cols = grid.shape
    for i in range(steps + 1):
        t = i / steps
        x = p0[0] + t * (p1[0] - p0[0])
        y = p0[1] + t * (p1[1] - p0[1])
        c = max(0, min(cols - 1, int(x / res)))
        r = max(0, min(rows - 1, int(y / res)))
        if grid[r, c] == 1:
            return False
    return True


def smooth_and_resample_path(
    raw_path: List[Tuple[float, float]],
    grid,
    res: float,
    spacing_m: float = 0.65,
) -> List[Tuple[float, float]]:
    if len(raw_path) <= 2:
        return raw_path

    # Greedy shortcut pruning
    pruned = [raw_path[0]]
    idx = 0
    while idx < len(raw_path) - 1:
        next_idx = len(raw_path) - 1
        while next_idx > idx + 1:
            if _line_is_clear(grid, raw_path[idx], raw_path[next_idx], res):
                break
            next_idx -= 1
        pruned.append(raw_path[next_idx])
        idx = next_idx

    # Linear resample
    dense: List[Tuple[float, float]] = [pruned[0]]
    for i in range(len(pruned) - 1):
        p0, p1 = pruned[i], pruned[i + 1]
        seg = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        n = max(1, int(math.ceil(seg / spacing_m)))
        for k in range(1, n + 1):
            t = k / n
            dense.append((p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1])))

    # Mild Laplacian smoothing while preserving obstacle clearance
    smoothed = dense[:]
    for _ in range(3):
        updated = smoothed[:]
        for i in range(1, len(smoothed) - 1):
            cx = 0.25 * smoothed[i - 1][0] + 0.5 * smoothed[i][0] + 0.25 * smoothed[i + 1][0]
            cy = 0.25 * smoothed[i - 1][1] + 0.5 * smoothed[i][1] + 0.25 * smoothed[i + 1][1]
            c = max(0, min(grid.shape[1] - 1, int(cx / res)))
            r = max(0, min(grid.shape[0] - 1, int(cy / res)))
            if grid[r, c] == 0:
                updated[i] = (cx, cy)
        smoothed = updated
    return smoothed


def plan_astar(
    arena: ArenaMap,
    start_xy: Tuple[float, float],
    goal_xy: Tuple[float, float],
) -> List[Tuple[float, float]]:
    """8-connected A* planner on clearance-weighted inflated occupancy grid."""
    grid = arena.inflated_grid
    cost_map = arena.dist_cost
    rows, cols = grid.shape

    sr, sc = _nearest_free_cell(grid, *arena.world_to_grid(*start_xy))
    gr, gc = _nearest_free_cell(grid, *arena.world_to_grid(*goal_xy))

    if (sr, sc) == (gr, gc):
        return [start_xy, goal_xy]

    neighbors = [
        (-1, 0, 1.0),
        (1, 0, 1.0),
        (0, -1, 1.0),
        (0, 1, 1.0),
        (-1, -1, math.sqrt(2.0)),
        (-1, 1, math.sqrt(2.0)),
        (1, -1, math.sqrt(2.0)),
        (1, 1, math.sqrt(2.0)),
    ]

    open_heap: List[Tuple[float, float, int, int]] = [(0.0, 0.0, sr, sc)]
    came_from = {}
    g_score = {(sr, sc): 0.0}
    closed = set()

    found = False
    while open_heap:
        _, g, r, c = heapq.heappop(open_heap)
        if (r, c) in closed:
            continue
        closed.add((r, c))

        if (r, c) == (gr, gc):
            found = True
            break

        for dr, dc, step_cost in neighbors:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < rows and 0 <= nc < cols):
                continue
            if grid[nr, nc] == 1 or (nr, nc) in closed:
                continue
            # Prevent diagonal corner cutting
            if dr != 0 and dc != 0 and (grid[r + dr, c] == 1 or grid[r, c + dc] == 1):
                continue
            ng = g + step_cost + float(cost_map[nr, nc])
            if ng < g_score.get((nr, nc), 1e18):
                g_score[(nr, nc)] = ng
                came_from[(nr, nc)] = (r, c)
                h = math.hypot(gr - nr, gc - nc)
                heapq.heappush(open_heap, (ng + h, ng, nr, nc))

    if not found:
        return [start_xy, goal_xy]

    path_cells = [(gr, gc)]
    cur = (gr, gc)
    while cur in came_from:
        cur = came_from[cur]
        path_cells.append(cur)
    path_cells.reverse()

    world_pts = [arena.grid_to_world(r, c) for r, c in path_cells]
    world_pts[0] = start_xy
    world_pts[-1] = goal_xy
    return smooth_and_resample_path(world_pts, grid, arena.resolution)


def _closest_path_index(state: VehicleState, path: List[Tuple[float, float]]) -> Tuple[int, float]:
    best_i = 0
    best_d = 1e9
    for i, (px, py) in enumerate(path):
        d = math.hypot(px - state.x, py - state.y)
        if d < best_d:
            best_d = d
            best_i = i
    return best_i, best_d


def _lookahead_point(
    state: VehicleState,
    path: List[Tuple[float, float]],
    closest_idx: int,
    lookahead_m: float,
) -> Tuple[float, float]:
    acc = 0.0
    for i in range(closest_idx, len(path) - 1):
        p0, p1 = path[i], path[i + 1]
        seg = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        acc += seg
        if acc >= lookahead_m:
            return p1
    return path[-1]


def _upcoming_curvature(path: List[Tuple[float, float]], idx: int, span: int = 5) -> float:
    if len(path) < 3:
        return 0.0
    i0 = max(0, idx)
    i1 = min(len(path) - 1, idx + max(2, span // 2))
    i2 = min(len(path) - 1, idx + span)
    if i0 == i1 or i1 == i2:
        return 0.0
    a0 = math.atan2(path[i1][1] - path[i0][1], path[i1][0] - path[i0][0])
    a1 = math.atan2(path[i2][1] - path[i1][1], path[i2][0] - path[i1][0])
    ds = max(0.3, math.hypot(path[i2][0] - path[i0][0], path[i2][1] - path[i0][1]))
    return abs(wrap_angle(a1 - a0)) / ds


class PathController:
    """Switchable Pure Pursuit + PID baseline vs. Receding-Horizon Eco-MPC."""

    def __init__(self, config: AMRConfig) -> None:
        self.cfg = config
        self.mode: str = "eco_mpc"  # "pid" | "eco_mpc"
        self.speed_integral = 0.0
        self.prev_speed_err = 0.0
        self.prev_accel_cmd = 0.0

    def reset(self, mode: Optional[str] = None) -> None:
        if mode in ("pid", "eco_mpc"):
            self.mode = mode
        self.speed_integral = 0.0
        self.prev_speed_err = 0.0
        self.prev_accel_cmd = 0.0

    def compute(
        self,
        state: VehicleState,
        path: List[Tuple[float, float]],
        arena: ArenaMap,
        lidar_ranges: List[float],
        dt: float,
    ) -> ControlCommand:
        if not path:
            return ControlCommand(0.0, 0.0, 0.0, 0.0, self.mode)

        goal_x, goal_y = path[-1]
        dist_to_goal = math.hypot(goal_x - state.x, goal_y - state.y)
        if dist_to_goal < 0.45:
            return ControlCommand(-min(1.5, state.v / max(dt, 0.05)), 0.0, 0.0, dist_to_goal, self.mode)

        closest_idx, tracking_err = _closest_path_index(state, path)
        lookahead_m = 1.65 + 0.45 * state.v if self.mode == "eco_mpc" else 1.25 + 0.25 * state.v
        tx, ty = _lookahead_point(state, path, closest_idx, lookahead_m)

        # Pure pursuit steering with heading error safety term
        alpha = wrap_angle(math.atan2(ty - state.y, tx - state.x) - state.yaw)
        ld = max(0.8, math.hypot(tx - state.x, ty - state.y))
        if abs(alpha) > math.radians(70.0):
            yaw_rate = max(-self.cfg.max_yaw_rate_rps, min(self.cfg.max_yaw_rate_rps, 2.4 * alpha))
        else:
            curvature = 2.0 * math.sin(alpha) / ld
            yaw_rate = max(-self.cfg.max_yaw_rate_rps, min(self.cfg.max_yaw_rate_rps, state.v * curvature + 0.65 * alpha))

        # Check front LiDAR clearance cone (±35°)
        n = len(lidar_ranges)
        front_clear = self.cfg.lidar_max_range_m
        if n >= 12:
            cone = max(2, n // 10)
            front_rays = [lidar_ranges[i % n] for i in range(-cone, cone + 1)]
            front_clear = min(front_rays)

        if self.mode == "pid":
            return self._compute_pid(state, path, closest_idx, tracking_err, dist_to_goal, alpha, yaw_rate, front_clear, dt)
        return self._compute_eco_mpc(state, path, arena, closest_idx, tracking_err, dist_to_goal, alpha, yaw_rate, front_clear)

    def _compute_pid(
        self,
        state: VehicleState,
        path: List[Tuple[float, float]],
        closest_idx: int,
        tracking_err: float,
        dist_to_goal: float,
        alpha: float,
        yaw_rate: float,
        front_clear: float,
        dt: float,
    ) -> ControlCommand:
        # Aggressive baseline: chases high speed regardless of grade/energy
        v_target = 2.45
        if dist_to_goal < 2.2:
            v_target = max(0.35, v_target * (dist_to_goal / 2.2))
        if abs(alpha) > math.radians(48.0):
            v_target = min(v_target, 0.95)
        if front_clear < 2.0:
            v_target = min(v_target, max(0.25, (front_clear - 0.8) * 1.1))

        err = v_target - state.v
        self.speed_integral = max(-2.5, min(2.5, self.speed_integral + err * dt))
        d_err = (err - self.prev_speed_err) / max(dt, 1e-3)
        self.prev_speed_err = err

        accel = 2.6 * err + 0.45 * self.speed_integral + 0.18 * d_err
        accel = max(-self.cfg.max_decel_mps2, min(self.cfg.max_accel_mps2, accel))
        self.prev_accel_cmd = accel
        return ControlCommand(accel, yaw_rate, v_target, tracking_err, "pid")

    def _compute_eco_mpc(
        self,
        state: VehicleState,
        path: List[Tuple[float, float]],
        arena: ArenaMap,
        closest_idx: int,
        tracking_err: float,
        dist_to_goal: float,
        alpha: float,
        yaw_rate: float,
        front_clear: float,
    ) -> ControlCommand:
        """Receding-horizon finite-set Eco-MPC minimizing energy + jerk + tracking cost."""
        c = self.cfg
        curv = _upcoming_curvature(path, closest_idx, span=6)
        base_cruise = 1.92 / (1.0 + 1.15 * curv)
        base_cruise = max(0.85, min(2.05, base_cruise))

        if dist_to_goal < 3.2:
            base_cruise = min(base_cruise, max(0.4, 2.0 * (dist_to_goal / 3.2)))
        if abs(alpha) > math.radians(50.0):
            base_cruise = min(base_cruise, 0.85)
        if front_clear < 2.4:
            base_cruise = min(base_cruise, max(0.25, (front_clear - 0.85) * 0.95))

        # Horizon rollout parameters
        candidates = [-1.4, -0.85, -0.45, -0.15, 0.0, 0.25, 0.55, 0.90]
        h_dt = 0.25
        steps = 6
        mass = c.nominal_mass_kg
        kt = 1.5 * c.pole_pairs * c.flux_linkage_wb

        best_cost = 1e18
        best_a = 0.0

        for a_cmd in candidates:
            v = state.v
            x, y, yaw = state.x, state.y, state.yaw
            cost = 0.0
            for k in range(steps):
                v_next = max(0.0, min(c.max_speed_mps, v + a_cmd * h_dt))
                v_mid = 0.5 * (v + v_next)
                grade_deg = arena.grade_at(x, y, yaw)
                theta = math.radians(grade_deg)

                # Advance approximate rollout pose along heading
                x += v_mid * math.cos(yaw) * h_dt
                y += v_mid * math.sin(yaw) * h_dt

                # Mechanical + estimated copper losses
                f_trac = (
                    mass * a_cmd
                    + mass * c.gravity * math.sin(theta)
                    + c.rolling_resistance_coeff * mass * c.gravity * math.cos(theta)
                    + 0.5 * c.air_density * c.drag_coeff_area * v_mid * v_mid
                )
                p_mech = f_trac * v_mid
                t_motor = (f_trac * c.wheel_radius_m) / (c.gear_ratio * c.gearbox_efficiency)
                i_est = t_motor / max(1e-5, kt)
                p_cu = 1.5 * (i_est ** 2) * c.rs_ohm_25c

                # Slope-adaptive eco speed target (gentle on climbs, smooth regen on descents)
                v_slope_opt = base_cruise
                if grade_deg > 2.5:
                    v_slope_opt = max(0.95, base_cruise - 0.055 * grade_deg)
                elif grade_deg < -2.5:
                    v_slope_opt = min(2.15, base_cruise + 0.025 * abs(grade_deg))

                # Objective weights: energy (with regen credit), speed tracking, jerk, safety
                energy_cost = max(0.0, p_mech) * 0.0042 + p_cu * 0.011
                regen_credit = -0.0022 * abs(min(0.0, p_mech)) if abs(a_cmd) <= 0.9 else 0.0
                speed_err_cost = 6.2 * ((v_next - v_slope_opt) ** 2)
                jerk_cost = 1.35 * ((a_cmd - self.prev_accel_cmd) ** 2) if k == 0 else 0.0
                obs_penalty = 0.0
                if front_clear < 1.9 and v_next > 0.7:
                    obs_penalty = 18.0 * (v_next - 0.7) ** 2

                cost += energy_cost + regen_credit + speed_err_cost + jerk_cost + obs_penalty
                v = v_next

            if cost < best_cost:
                best_cost = cost
                best_a = a_cmd

        self.prev_accel_cmd = best_a
        return ControlCommand(best_a, yaw_rate, base_cruise, tracking_err, "eco_mpc")
