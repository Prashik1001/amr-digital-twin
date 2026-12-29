"""A* global planner + PID, Eco-MPC, and RL (PPO) controllers with dynamic obstacle DWA avoidance."""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np

from .config import AMRConfig
from .dynamic_obstacles import DynamicObstacle
from .dynamics import VehicleState, wrap_angle
from .lidar_map import ArenaMap

PPO_ZIP_PATH = Path(__file__).resolve().parent.parent / "ml" / "artifacts" / "ppo_eco_policy.zip"


@dataclass
class ControlCommand:
    accel_cmd_mps2: float
    yaw_rate_cmd_rps: float
    target_speed_mps: float
    tracking_error_m: float
    controller_mode: str
    avoiding_dynamic: bool = False
    policy_source: str = ""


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

    dense: List[Tuple[float, float]] = [pruned[0]]
    for i in range(len(pruned) - 1):
        p0, p1 = pruned[i], pruned[i + 1]
        seg = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        n = max(1, int(math.ceil(seg / spacing_m)))
        for k in range(1, n + 1):
            t = k / n
            dense.append((p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1])))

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
            if dr != 0 and dc != 0 and (grid[r + dr, c] == 1 or grid[r, c + dc] == 1):
                continue
            ng = g + step_cost + float(cost_map[nr, nc])
            if ng < g_score.get((nr, nc), 1e18):
                g_score[(nr, nc)] = ng
                came_from[(nr, nc)] = (r, c)
                heapq.heappush(open_heap, (ng + math.hypot(gr - nr, gc - nc), ng, nr, nc))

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
        acc += math.hypot(p1[0] - p0[0], p1[1] - p0[1])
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
    """Switchable Pure Pursuit + PID, Eco-MPC, and RL (PPO) with DWA dynamic obstacle avoidance."""

    def __init__(self, config: AMRConfig) -> None:
        self.cfg = config
        self.mode: str = "eco_mpc"  # "pid" | "eco_mpc" | "ppo_rl"
        self.speed_integral = 0.0
        self.prev_speed_err = 0.0
        self.prev_accel_cmd = 0.0
        self._ppo_model = None
        self.ppo_policy_source = "distilled_policy"
        self._try_load_ppo()

    def _try_load_ppo(self) -> None:
        if not PPO_ZIP_PATH.exists():
            return
        try:
            from stable_baselines3 import PPO

            self._ppo_model = PPO.load(str(PPO_ZIP_PATH))
            self.ppo_policy_source = "ppo_trained"
        except Exception:
            self._ppo_model = None
            self.ppo_policy_source = "distilled_policy"

    def reset(self, mode: Optional[str] = None) -> None:
        if mode in ("pid", "eco_mpc", "ppo_rl"):
            self.mode = mode
        self.speed_integral = 0.0
        self.prev_speed_err = 0.0
        self.prev_accel_cmd = 0.0

    def _dynamic_obstacle_dwa(
        self,
        state: VehicleState,
        dynamic_obstacles: List[DynamicObstacle],
        base_yaw_rate: float,
    ) -> Tuple[bool, float, float]:
        """Lightweight Dynamic Window check for nearby moving forklifts & workers.

        Returns (is_avoiding, max_safe_speed_mps, yaw_rate_nudge_rps).
        """
        if not dynamic_obstacles:
            return False, self.cfg.max_speed_mps, 0.0

        avoiding = False
        safe_v = self.cfg.max_speed_mps
        yaw_nudge = 0.0

        for obs in dynamic_obstacles:
            dx = obs.x - state.x
            dy = obs.y - state.y
            dist = math.hypot(dx, dy)
            clearance = dist - (obs.radius + 0.65)
            bearing = wrap_angle(math.atan2(dy, dx) - state.yaw)

            # Predict closing distance over next 1.2 s
            fut_dx = (obs.x + obs.vx * 1.1) - (state.x + state.v * math.cos(state.yaw) * 1.1)
            fut_dy = (obs.y + obs.vy * 1.1) - (state.y + state.v * math.sin(state.yaw) * 1.1)
            fut_dist = math.hypot(fut_dx, fut_dy) - (obs.radius + 0.65)

            if abs(bearing) < math.radians(65.0) and (clearance < 3.6 or fut_dist < 1.8):
                avoiding = True
                # Yield smoothly if directly ahead
                if clearance < 0.7 or fut_dist < 0.6:
                    safe_v = min(safe_v, 0.0)
                else:
                    safe_v = min(safe_v, max(0.35, clearance * 0.42))
                # Gentle lateral avoidance steering away from dynamic obstacle
                steer_sign = -1.0 if bearing >= 0.0 else 1.0
                yaw_nudge += steer_sign * 0.48 * max(0.0, 1.0 - clearance / 4.2)

        return avoiding, safe_v, max(-0.85, min(0.85, yaw_nudge + 0.0 * base_yaw_rate))

    def compute(
        self,
        state: VehicleState,
        path: List[Tuple[float, float]],
        arena: ArenaMap,
        lidar_ranges: List[float],
        dt: float,
        dynamic_obstacles: Optional[List[DynamicObstacle]] = None,
        soc: float = 0.8,
        motor_temp_c: float = 25.0,
    ) -> ControlCommand:
        if not path:
            return ControlCommand(0.0, 0.0, 0.0, 0.0, self.mode)

        goal_x, goal_y = path[-1]
        dist_to_goal = math.hypot(goal_x - state.x, goal_y - state.y)
        if dist_to_goal < 0.45:
            return ControlCommand(-min(1.5, state.v / max(dt, 0.05)), 0.0, 0.0, dist_to_goal, self.mode)

        closest_idx, tracking_err = _closest_path_index(state, path)
        lookahead_m = 1.65 + 0.45 * state.v if self.mode != "pid" else 1.25 + 0.25 * state.v
        tx, ty = _lookahead_point(state, path, closest_idx, lookahead_m)

        alpha = wrap_angle(math.atan2(ty - state.y, tx - state.x) - state.yaw)
        ld = max(0.8, math.hypot(tx - state.x, ty - state.y))
        if abs(alpha) > math.radians(70.0):
            yaw_rate = max(-self.cfg.max_yaw_rate_rps, min(self.cfg.max_yaw_rate_rps, 2.4 * alpha))
        else:
            curvature = 2.0 * math.sin(alpha) / ld
            yaw_rate = max(
                -self.cfg.max_yaw_rate_rps,
                min(self.cfg.max_yaw_rate_rps, state.v * curvature + 0.65 * alpha),
            )

        # Static front LiDAR cone check
        n = len(lidar_ranges)
        front_clear = self.cfg.lidar_max_range_m
        if n >= 12:
            cone = max(2, n // 10)
            front_clear = min(lidar_ranges[i % n] for i in range(-cone, cone + 1))

        # Dynamic obstacle DWA layer
        avoiding, dyn_safe_v, yaw_nudge = self._dynamic_obstacle_dwa(state, dynamic_obstacles or [], yaw_rate)
        if avoiding:
            yaw_rate = max(-self.cfg.max_yaw_rate_rps, min(self.cfg.max_yaw_rate_rps, yaw_rate + yaw_nudge))

        if self.mode == "pid":
            cmd = self._compute_pid(state, tracking_err, dist_to_goal, alpha, yaw_rate, front_clear, dyn_safe_v, dt)
        elif self.mode == "ppo_rl":
            cmd = self._compute_ppo_rl(
                state, path, arena, closest_idx, tracking_err, dist_to_goal, alpha, yaw_rate, front_clear, dyn_safe_v, soc, motor_temp_c
            )
        else:
            cmd = self._compute_eco_mpc(
                state, path, arena, closest_idx, tracking_err, dist_to_goal, alpha, yaw_rate, front_clear, dyn_safe_v
            )

        cmd.avoiding_dynamic = avoiding
        return cmd

    def _compute_pid(
        self,
        state: VehicleState,
        tracking_err: float,
        dist_to_goal: float,
        alpha: float,
        yaw_rate: float,
        front_clear: float,
        dyn_safe_v: float,
        dt: float,
    ) -> ControlCommand:
        v_target = 2.45
        if dist_to_goal < 2.2:
            v_target = max(0.35, v_target * (dist_to_goal / 2.2))
        if abs(alpha) > math.radians(48.0):
            v_target = min(v_target, 0.95)
        if front_clear < 2.0:
            v_target = min(v_target, max(0.25, (front_clear - 0.8) * 1.1))
        v_target = min(v_target, dyn_safe_v)

        err = v_target - state.v
        self.speed_integral = max(-2.5, min(2.5, self.speed_integral + err * dt))
        d_err = (err - self.prev_speed_err) / max(dt, 1e-3)
        self.prev_speed_err = err

        accel = 2.6 * err + 0.45 * self.speed_integral + 0.18 * d_err
        accel = max(-self.cfg.max_decel_mps2, min(self.cfg.max_accel_mps2, accel))
        self.prev_accel_cmd = accel
        return ControlCommand(accel, yaw_rate, v_target, tracking_err, "pid", policy_source="pid_baseline")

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
        dyn_safe_v: float,
    ) -> ControlCommand:
        c = self.cfg
        curv = _upcoming_curvature(path, closest_idx, span=6)
        base_cruise = max(0.85, min(2.05, 1.92 / (1.0 + 1.15 * curv)))

        if dist_to_goal < 3.2:
            base_cruise = min(base_cruise, max(0.4, 2.0 * (dist_to_goal / 3.2)))
        if abs(alpha) > math.radians(50.0):
            base_cruise = min(base_cruise, 0.85)
        if front_clear < 2.4:
            base_cruise = min(base_cruise, max(0.25, (front_clear - 0.85) * 0.95))
        base_cruise = min(base_cruise, dyn_safe_v)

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

                x += v_mid * math.cos(yaw) * h_dt
                y += v_mid * math.sin(yaw) * h_dt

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

                v_slope_opt = base_cruise
                if grade_deg > 2.5:
                    v_slope_opt = max(0.95, base_cruise - 0.055 * grade_deg)
                elif grade_deg < -2.5:
                    v_slope_opt = min(2.15, base_cruise + 0.025 * abs(grade_deg))

                energy_cost = max(0.0, p_mech) * 0.0042 + p_cu * 0.011
                regen_credit = -0.0022 * abs(min(0.0, p_mech)) if abs(a_cmd) <= 0.9 else 0.0
                speed_err_cost = 6.2 * ((v_next - v_slope_opt) ** 2)
                jerk_cost = 1.35 * ((a_cmd - self.prev_accel_cmd) ** 2) if k == 0 else 0.0
                obs_penalty = 18.0 * (v_next - 0.7) ** 2 if (front_clear < 1.9 and v_next > 0.7) else 0.0

                cost += energy_cost + regen_credit + speed_err_cost + jerk_cost + obs_penalty
                v = v_next

            if cost < best_cost:
                best_cost = cost
                best_a = a_cmd

        self.prev_accel_cmd = best_a
        return ControlCommand(best_a, yaw_rate, base_cruise, tracking_err, "eco_mpc", policy_source="receding_horizon_mpc")

    def _compute_ppo_rl(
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
        dyn_safe_v: float,
        soc: float,
        motor_temp_c: float,
    ) -> ControlCommand:
        c = self.cfg
        g_now = arena.grade_at(state.x, state.y, state.yaw)
        g_3 = arena.grade_at(state.x + 3.0 * math.cos(state.yaw), state.y + 3.0 * math.sin(state.yaw), state.yaw)
        g_6 = arena.grade_at(state.x + 6.0 * math.cos(state.yaw), state.y + 6.0 * math.sin(state.yaw), state.yaw)

        obs = np.array(
            [
                state.v / c.max_speed_mps,
                g_now / 12.0,
                g_3 / 12.0,
                g_6 / 12.0,
                soc,
                (motor_temp_c - 25.0) / 80.0,
                self.prev_accel_cmd / c.max_accel_mps2,
                min(1.0, dist_to_goal / 48.0),
            ],
            dtype=np.float32,
        )

        if self._ppo_model is not None:
            action, _ = self._ppo_model.predict(obs, deterministic=True)
            a_cmd = float(np.clip(action[0], -1.0, 1.0)) * 1.4
            source = "ppo_trained"
        else:
            # Smooth pure-NumPy slope-preview neural eco policy (runs out of the box prior to SB3 training)
            curv = _upcoming_curvature(path, closest_idx, span=6)
            v_target = max(0.8, min(1.88, 1.76 / (1.0 + 1.25 * curv)))
            v_target += -0.048 * max(0.0, g_now) + 0.03 * max(0.0, -g_3)
            v_target = max(0.7, min(1.98, v_target))
            if motor_temp_c > 58.0:
                v_target *= 0.88
            # Mild tanh policy mapping tracking error + upcoming grade anticipation to smooth accel
            err_n = (v_target - state.v) / 0.85
            grade_anticipation = -0.22 * (g_3 / 12.0) - 0.14 * (g_6 / 12.0)
            a_cmd = 1.05 * math.tanh(1.15 * err_n + grade_anticipation)
            source = "distilled_policy"

        # Enforce hard safety envelope for goal, turning, LiDAR, and moving obstacles
        v_safe_cap = dyn_safe_v
        if dist_to_goal < 2.8:
            v_safe_cap = min(v_safe_cap, max(0.35, 1.8 * (dist_to_goal / 2.8)))
        if abs(alpha) > math.radians(52.0):
            v_safe_cap = min(v_safe_cap, 0.8)
        if front_clear < 2.2:
            v_safe_cap = min(v_safe_cap, max(0.2, (front_clear - 0.85) * 0.9))

        if state.v > v_safe_cap + 0.05:
            a_cmd = min(a_cmd, -min(1.5, (state.v - v_safe_cap) * 1.9))

        a_cmd = max(-c.max_decel_mps2, min(1.15, a_cmd))
        self.prev_accel_cmd = 0.7 * a_cmd + 0.3 * self.prev_accel_cmd
        return ControlCommand(self.prev_accel_cmd, yaw_rate, v_safe_cap, tracking_err, "ppo_rl", policy_source=source)
