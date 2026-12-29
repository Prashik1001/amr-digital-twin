"""Dual Extended Kalman Filter (EKF) for BMS (SOC/Vrc/R0) and Localization Sensor Fusion."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .battery_ecm import _cell_ocv_v
from .config import AMRConfig
from .dynamics import wrap_angle


@dataclass
class BMSEKFOutput:
    soc_ekf_pct: float
    soc_coulomb_pct: float
    soc_true_pct: float
    r0_ekf_mohm: float
    soc_err_ekf_pct: float
    soc_err_coulomb_pct: float
    v_innov_v: float


@dataclass
class LocEKFOutput:
    x_ekf: float
    y_ekf: float
    yaw_ekf: float
    x_odom: float
    y_odom: float
    yaw_odom: float
    err_ekf_m: float
    err_odom_m: float
    sigma_pos_m: float


class BMSEKF:
    """Joint EKF estimating [SOC, V_rc, R0] from noisy pack voltage and current."""

    def __init__(self, config: AMRConfig) -> None:
        self.cfg = config
        self.x = np.array([config.initial_soc, 0.0, config.r0_ohm_25c], dtype=np.float64)
        self.P = np.diag([0.04, 0.05, 0.008]).astype(np.float64)
        self.Q = np.diag([1.5e-7, 2.0e-5, 2.5e-6]).astype(np.float64)
        self.R = np.array([[0.09]], dtype=np.float64)
        self.soc_coulomb = config.initial_soc
        self.last_innov_v = 0.0

    def reset(self, true_soc: float, init_soc_bias: float = 0.09) -> None:
        # Intentionally seed both EKF & pure Coulomb counter with an initial SOC error
        # so convergence vs. persistent bias is unmistakably visible on telemetry plots.
        biased = max(0.08, min(0.98, true_soc + init_soc_bias))
        self.x = np.array([biased, 0.0, self.cfg.r0_ohm_25c], dtype=np.float64)
        self.soc_coulomb = biased
        self.P = np.diag([0.035, 0.04, 0.006]).astype(np.float64)
        self.last_innov_v = 0.0

    def _ocv_and_slope(self, soc: float) -> tuple[float, float]:
        ns = self.cfg.cells_series
        eps = 1e-4
        s0 = max(0.001, min(0.999, soc))
        ocv = ns * _cell_ocv_v(s0)
        d_ocv = ns * (_cell_ocv_v(min(1.0, s0 + eps)) - _cell_ocv_v(max(0.0, s0 - eps))) / (2.0 * eps)
        return ocv, d_ocv

    def step(
        self,
        meas_current_a: float,
        meas_voltage_v: float,
        true_soc: float,
        dt: float,
    ) -> BMSEKFOutput:
        cap_c = self.cfg.nominal_capacity_ah * 3600.0
        tau = max(0.1, self.cfg.r1_ohm * self.cfg.c1_f)
        alpha = math.exp(-dt / tau)

        # Open-loop Coulomb counting baseline (never corrects initial bias or drift)
        self.soc_coulomb = max(0.02, min(1.0, self.soc_coulomb - (meas_current_a * dt) / cap_c))

        # --- Predict ---
        soc_p = max(0.02, min(1.0, self.x[0] - (meas_current_a * dt) / cap_c))
        vrc_p = alpha * self.x[1] + meas_current_a * self.cfg.r1_ohm * (1.0 - alpha)
        r0_p = max(0.03, min(0.45, self.x[2]))
        x_pred = np.array([soc_p, vrc_p, r0_p], dtype=np.float64)

        F = np.array([[1.0, 0.0, 0.0], [0.0, alpha, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        P_pred = F @ self.P @ F.T + self.Q

        # --- Update ---
        ocv_p, d_ocv = self._ocv_and_slope(x_pred[0])
        v_hat = ocv_p - x_pred[1] - meas_current_a * x_pred[2]
        innov = meas_voltage_v - v_hat
        self.last_innov_v = float(innov)

        H = np.array([[d_ocv, -1.0, -meas_current_a]], dtype=np.float64)
        # Gate extreme R0 noise updates at very low current excitation
        r_meas = float(self.R[0, 0]) if abs(meas_current_a) > 1.5 else float(self.R[0, 0]) * 4.5
        S = float((H @ P_pred @ H.T)[0, 0]) + r_meas
        K = (P_pred @ H.T) / max(1e-9, S)

        self.x = x_pred + (K.flatten() * innov)
        self.x[0] = max(0.02, min(1.0, self.x[0]))
        self.x[1] = max(-10.0, min(10.0, self.x[1]))
        self.x[2] = max(0.03, min(0.45, self.x[2]))

        I_KH = np.eye(3) - K @ H
        self.P = I_KH @ P_pred @ I_KH.T + K * r_meas @ K.T
        self.P = 0.5 * (self.P + self.P.T)

        return BMSEKFOutput(
            soc_ekf_pct=float(self.x[0] * 100.0),
            soc_coulomb_pct=float(self.soc_coulomb * 100.0),
            soc_true_pct=float(true_soc * 100.0),
            r0_ekf_mohm=float(self.x[2] * 1000.0),
            soc_err_ekf_pct=float((self.x[0] - true_soc) * 100.0),
            soc_err_coulomb_pct=float((self.soc_coulomb - true_soc) * 100.0),
            v_innov_v=float(innov),
        )


class LocalizationEKF:
    """2D planar pose EKF fusing noisy wheel odometry + IMU yaw-rate + periodic LiDAR fixes."""

    def __init__(self) -> None:
        self.x = np.zeros(3, dtype=np.float64)
        self.odom = np.zeros(3, dtype=np.float64)
        self.P = np.diag([0.08, 0.08, 0.02]).astype(np.float64)
        self.Q = np.diag([0.015, 0.015, 0.004]).astype(np.float64)
        self.R = np.diag([0.09, 0.09, 0.018]).astype(np.float64)
        self.rng = np.random.default_rng(77)
        self._step_counter = 0

    def reset(self, x: float, y: float, yaw: float) -> None:
        self.x = np.array([x, y, yaw], dtype=np.float64)
        self.odom = np.array([x, y, yaw], dtype=np.float64)
        self.P = np.diag([0.05, 0.05, 0.015]).astype(np.float64)
        self._step_counter = 0

    def step(
        self,
        true_x: float,
        true_y: float,
        true_yaw: float,
        true_v: float,
        true_yaw_rate: float,
        dt: float,
    ) -> LocEKFOutput:
        self._step_counter += 1

        # Simulate realistic noisy wheel encoder + biased IMU gyroscope
        v_noisy = true_v * 1.03 + float(self.rng.normal(0.0, 0.06)) if true_v > 0.02 else 0.0
        w_noisy = true_yaw_rate + (0.028 if true_v > 0.02 else 0.0) + float(self.rng.normal(0.0, 0.025))

        # Uncorrected dead-reckoning pose (accumulates visible drift)
        self.odom[0] += v_noisy * math.cos(self.odom[2]) * dt
        self.odom[1] += v_noisy * math.sin(self.odom[2]) * dt
        self.odom[2] = wrap_angle(self.odom[2] + w_noisy * dt)

        # --- EKF Predict ---
        psi = self.x[2]
        x_pred = np.array(
            [
                self.x[0] + v_noisy * math.cos(psi) * dt,
                self.x[1] + v_noisy * math.sin(psi) * dt,
                wrap_angle(psi + w_noisy * dt),
            ],
            dtype=np.float64,
        )
        F = np.array(
            [
                [1.0, 0.0, -v_noisy * math.sin(psi) * dt],
                [0.0, 1.0, v_noisy * math.cos(psi) * dt],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        P_pred = F @ self.P @ F.T + self.Q

        # --- Periodic LiDAR/Anchor Scan-Matching Update (~4 Hz) ---
        if self._step_counter % 5 == 0:
            z = np.array(
                [
                    true_x + float(self.rng.normal(0.0, 0.14)),
                    true_y + float(self.rng.normal(0.0, 0.14)),
                    wrap_angle(true_yaw + float(self.rng.normal(0.0, 0.05))),
                ],
                dtype=np.float64,
            )
            innov = z - x_pred
            innov[2] = wrap_angle(innov[2])

            S = P_pred + self.R
            K = P_pred @ np.linalg.inv(S)
            self.x = x_pred + K @ innov
            self.x[2] = wrap_angle(self.x[2])

            I_K = np.eye(3) - K
            self.P = I_K @ P_pred @ I_K.T + K @ self.R @ K.T
            self.P = 0.5 * (self.P + self.P.T)
        else:
            self.x = x_pred
            self.P = P_pred

        err_ekf = math.hypot(self.x[0] - true_x, self.x[1] - true_y)
        err_odom = math.hypot(self.odom[0] - true_x, self.odom[1] - true_y)
        sigma_pos = math.sqrt(max(0.0, float(self.P[0, 0] + self.P[1, 1])))

        return LocEKFOutput(
            x_ekf=float(self.x[0]),
            y_ekf=float(self.x[1]),
            yaw_ekf=float(self.x[2]),
            x_odom=float(self.odom[0]),
            y_odom=float(self.odom[1]),
            yaw_odom=float(self.odom[2]),
            err_ekf_m=err_ekf,
            err_odom_m=err_odom,
            sigma_pos_m=sigma_pos,
        )
