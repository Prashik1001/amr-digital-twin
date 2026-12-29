"""Longitudinal vehicle traction dynamics and planar pose kinematics."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .config import AMRConfig
from .faults import FaultState


@dataclass
class VehicleState:
    x: float = 3.0
    y: float = 12.0
    yaw: float = 0.0
    v: float = 0.0
    a: float = 0.0
    yaw_rate: float = 0.0
    grade_deg: float = 0.0
    distance_m: float = 0.0


@dataclass
class TractionDemand:
    required_force_n: float
    inertia_force_n: float
    grade_force_n: float
    rolling_force_n: float
    aero_force_n: float
    drag_fault_force_n: float
    wheel_torque_nm: float
    motor_torque_cmd_nm: float
    motor_omega_rps: float
    effective_mass_kg: float


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def compute_traction_demand(
    v_mps: float,
    a_cmd_mps2: float,
    grade_deg: float,
    cfg: AMRConfig,
    fault: FaultState,
) -> TractionDemand:
    """Compute required traction force and equivalent motor shaft torque."""
    mass = cfg.nominal_mass_kg + fault.extra_mass_kg()
    theta = math.radians(grade_deg)

    f_inertia = mass * a_cmd_mps2
    f_grade = mass * cfg.gravity * math.sin(theta)
    roll_sign = 1.0 if v_mps > 0.02 else (0.0 if abs(v_mps) <= 0.02 and abs(a_cmd_mps2) < 0.01 else 1.0)
    f_roll = roll_sign * cfg.rolling_resistance_coeff * fault.rolling_resistance_mult() * mass * cfg.gravity * math.cos(theta)
    f_aero = 0.5 * cfg.air_density * cfg.drag_coeff_area * v_mps * abs(v_mps)
    f_drag_fault = fault.extra_drag_force_n() * (1.0 if v_mps > 0.05 else 0.0)

    f_total = f_inertia + f_grade + f_roll + f_aero + f_drag_fault
    t_wheel = f_total * cfg.wheel_radius_m

    if t_wheel >= 0.0:
        t_motor = t_wheel / (cfg.gear_ratio * cfg.gearbox_efficiency)
    else:
        t_motor = (t_wheel * cfg.gearbox_efficiency) / cfg.gear_ratio

    omega_m = (v_mps / cfg.wheel_radius_m) * cfg.gear_ratio

    return TractionDemand(
        required_force_n=f_total,
        inertia_force_n=f_inertia,
        grade_force_n=f_grade,
        rolling_force_n=f_roll,
        aero_force_n=f_aero,
        drag_fault_force_n=f_drag_fault,
        wheel_torque_nm=t_wheel,
        motor_torque_cmd_nm=t_motor,
        motor_omega_rps=omega_m,
        effective_mass_kg=mass,
    )


def integrate_vehicle_state(
    state: VehicleState,
    actual_motor_torque_nm: float,
    yaw_rate_cmd_rps: float,
    grade_deg: float,
    dt: float,
    cfg: AMRConfig,
    fault: FaultState,
) -> float:
    """Forward-integrate vehicle longitudinal and planar state using actual motor torque."""
    mass = cfg.nominal_mass_kg + fault.extra_mass_kg()
    theta = math.radians(grade_deg)

    # Convert actual electromagnetic torque back to wheel force
    if actual_motor_torque_nm >= 0.0:
        t_wheel = actual_motor_torque_nm * cfg.gear_ratio * cfg.gearbox_efficiency
    else:
        t_wheel = (actual_motor_torque_nm * cfg.gear_ratio) / cfg.gearbox_efficiency

    f_drive = t_wheel / cfg.wheel_radius_m
    f_grade = mass * cfg.gravity * math.sin(theta)
    f_roll = (
        cfg.rolling_resistance_coeff * fault.rolling_resistance_mult() * mass * cfg.gravity * math.cos(theta)
        if state.v > 0.02
        else 0.0
    )
    f_aero = 0.5 * cfg.air_density * cfg.drag_coeff_area * state.v * abs(state.v)
    f_drag_fault = fault.extra_drag_force_n() if state.v > 0.05 else 0.0

    accel = (f_drive - f_grade - f_roll - f_aero - f_drag_fault) / mass
    accel = max(-cfg.max_decel_mps2 * 1.4, min(cfg.max_accel_mps2 * 1.4, accel))

    v_next = max(0.0, min(cfg.max_speed_mps * 1.1, state.v + accel * dt))
    yaw_rate = max(-cfg.max_yaw_rate_rps, min(cfg.max_yaw_rate_rps, yaw_rate_cmd_rps))
    yaw_next = wrap_angle(state.yaw + yaw_rate * dt)

    v_avg = 0.5 * (state.v + v_next)
    dx = v_avg * math.cos(state.yaw + 0.5 * yaw_rate * dt) * dt
    dy = v_avg * math.sin(state.yaw + 0.5 * yaw_rate * dt) * dt

    state.x += dx
    state.y += dy
    state.yaw = yaw_next
    state.v = v_next
    state.a = accel
    state.yaw_rate = yaw_rate
    state.grade_deg = grade_deg
    state.distance_m += math.hypot(dx, dy)

    return f_drive
