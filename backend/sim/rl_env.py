"""Gymnasium RL environment for training a PPO eco-driving agent on the AMR powertrain."""

from __future__ import annotations

import math
from typing import Any, Dict, Tuple

import numpy as np

from .battery_ecm import BatteryPackECM
from .config import AMRConfig
from .dynamics import compute_traction_demand
from .faults import FaultState
from .pmsm_foc import PMSMDriveFOC

try:
    import gymnasium as gym
    from gymnasium import spaces

    HAS_GYM = True
except ImportError:
    gym = None  # type: ignore
    spaces = None  # type: ignore
    HAS_GYM = False


class _BaseAMRPowertrainEnv:
    """1D longitudinal eco-driving episode over randomized sloped warehouse tracks."""

    def __init__(self, max_steps: int = 240) -> None:
        self.cfg = AMRConfig()
        self.max_steps = max_steps
        self.battery = BatteryPackECM(self.cfg)
        self.motor = PMSMDriveFOC(self.cfg)
        self.fault = FaultState()
        self.rng = np.random.default_rng(42)

        self.v = 0.0
        self.dist = 0.0
        self.target_dist = 48.0
        self.prev_a = 0.0
        self.step_idx = 0
        self.phase_a = 0.0
        self.phase_b = 0.0

    def _grade_at(self, s: float) -> float:
        # Smooth hill profile combining climbs (+11 deg) and descents (-11 deg)
        return float(
            6.5 * math.sin(0.18 * s + self.phase_a)
            + 4.5 * math.sin(0.37 * s + self.phase_b)
        )

    def _obs(self) -> np.ndarray:
        g_now = self._grade_at(self.dist)
        g_ahead_3 = self._grade_at(self.dist + 3.0)
        g_ahead_6 = self._grade_at(self.dist + 6.0)
        rem = max(0.0, self.target_dist - self.dist) / self.target_dist
        return np.array(
            [
                self.v / self.cfg.max_speed_mps,
                g_now / 12.0,
                g_ahead_3 / 12.0,
                g_ahead_6 / 12.0,
                self.battery.soc,
                (self.motor.temp_c - 25.0) / 80.0,
                self.prev_a / self.cfg.max_accel_mps2,
                rem,
            ],
            dtype=np.float32,
        )

    def reset_env(self, seed: int | None = None) -> Tuple[np.ndarray, Dict[str, Any]]:
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        self.battery.reset(initial_soc=float(self.rng.uniform(0.55, 0.90)))
        self.motor.reset()
        self.v = 0.0
        self.dist = 0.0
        self.prev_a = 0.0
        self.step_idx = 0
        self.phase_a = float(self.rng.uniform(0.0, 2.0 * math.pi))
        self.phase_b = float(self.rng.uniform(0.0, 2.0 * math.pi))
        return self._obs(), {}

    def step_env(self, action: np.ndarray) -> Tuple[np.ndarray, float, bool, bool, Dict[str, Any]]:
        dt = 0.2
        a_cmd = float(np.clip(action[0], -1.0, 1.0)) * 1.4
        grade = self._grade_at(self.dist)

        demand = compute_traction_demand(self.v, a_cmd, grade, self.cfg, self.fault)
        v_bus = self.battery.estimate_ocv() - self.battery.v_rc
        motor_out = self.motor.step(demand.motor_torque_cmd_nm, demand.motor_omega_rps, v_bus, dt, self.fault)
        batt_out = self.battery.step(motor_out.elec_power_w, dt, self.fault)

        v_next = max(0.0, min(self.cfg.max_speed_mps, self.v + a_cmd * dt))
        ds = 0.5 * (self.v + v_next) * dt
        self.v = v_next
        self.dist += ds
        self.step_idx += 1

        # Multi-objective eco-driving reward: progress - energy + regen - jerk - temp
        energy_wh = (max(0.0, batt_out.power_kw) * 1000.0) * (dt / 3600.0)
        regen_wh = (max(0.0, -batt_out.power_kw) * 1000.0) * (dt / 3600.0)
        jerk = abs(a_cmd - self.prev_a)
        temp_pen = max(0.0, self.motor.temp_c - 65.0) * 0.02

        reward = (
            1.45 * ds
            - 2.6 * energy_wh
            + 1.9 * regen_wh
            - 0.14 * jerk
            - temp_pen
            - (0.25 if self.v < 0.3 else 0.0)
        )
        self.prev_a = a_cmd

        terminated = self.dist >= self.target_dist
        truncated = self.step_idx >= self.max_steps
        if terminated:
            reward += 8.0

        info = {
            "distance_m": self.dist,
            "power_kw": batt_out.power_kw,
            "soc": self.battery.soc,
            "motor_temp_c": self.motor.temp_c,
        }
        return self._obs(), float(reward), terminated, truncated, info


if HAS_GYM:

    class AMRPowertrainEnv(gym.Env, _BaseAMRPowertrainEnv):  # type: ignore[misc]
        """Standard Gymnasium wrapper compatible with Stable-Baselines3 PPO."""

        metadata = {"render_modes": []}

        def __init__(self, max_steps: int = 240) -> None:
            gym.Env.__init__(self)
            _BaseAMRPowertrainEnv.__init__(self, max_steps=max_steps)
            self.observation_space = spaces.Box(low=-2.5, high=2.5, shape=(8,), dtype=np.float32)
            self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(1,), dtype=np.float32)

        def reset(self, *, seed: int | None = None, options: dict | None = None):
            return self.reset_env(seed=seed)

        def step(self, action):
            return self.step_env(action)

else:

    class AMRPowertrainEnv(_BaseAMRPowertrainEnv):  # type: ignore[no-redef]
        """Fallback stub when gymnasium is not installed."""

        pass
