"""Physical parameters for the 250 kg industrial AMR and traction powertrain."""

from __future__ import annotations

import csv
from dataclasses import dataclass
from pathlib import Path
from typing import Dict


@dataclass
class AMRConfig:
    # Simulation timing
    dt: float = 0.05  # 20 Hz fixed-timestep closed-loop control
    ambient_temp_c: float = 25.0

    # Mechanical & chassis parameters
    base_mass_kg: float = 250.0
    nominal_payload_kg: float = 50.0
    wheel_radius_m: float = 0.15
    wheel_base_m: float = 0.68
    vehicle_length_m: float = 1.15
    vehicle_width_m: float = 0.78
    gear_ratio: float = 12.0
    gearbox_efficiency: float = 0.92
    rolling_resistance_coeff: float = 0.018
    drag_coeff_area: float = 0.42  # Cd * A [m^2]
    air_density: float = 1.225
    gravity: float = 9.81
    max_speed_mps: float = 2.6
    max_accel_mps2: float = 1.6
    max_decel_mps2: float = 2.0
    max_yaw_rate_rps: float = 1.8

    # PMSM traction motor (48 V, ~2 kW peak IPMSM)
    pole_pairs: int = 4
    rs_ohm_25c: float = 0.065
    cu_temp_coeff: float = 0.00393
    ld_h: float = 0.00028
    lq_h: float = 0.00038
    flux_linkage_wb: float = 0.026
    max_phase_current_a: float = 80.0
    max_motor_torque_nm: float = 12.0
    max_motor_omega_rps: float = 240.0
    iron_loss_kh: float = 0.018  # hysteresis coefficient
    iron_loss_ke: float = 0.000045  # eddy-current coefficient
    inverter_base_loss_w: float = 14.0
    inverter_r_on_ohm: float = 0.012
    motor_c_th_jpk: float = 850.0
    motor_r_th_kpw: float = 0.42
    motor_temp_limit_c: float = 115.0

    # Li-ion battery pack (13S, nominal 48.1 V, 12 Ah -> ~577 Wh)
    cells_series: int = 13
    nominal_capacity_ah: float = 12.0
    initial_soc: float = 0.82
    r0_ohm_25c: float = 0.065
    r1_ohm: float = 0.030
    c1_f: float = 400.0
    max_discharge_current_a: float = 90.0
    max_charge_current_a: float = 28.0
    regen_soc_cutoff: float = 0.98
    min_pack_voltage_v: float = 39.0
    batt_c_th_jpk: float = 1400.0
    batt_r_th_kpw: float = 0.55
    batt_temp_limit_c: float = 60.0

    # LiDAR sensor parameters
    lidar_num_rays: int = 36
    lidar_max_range_m: float = 11.0
    robot_safety_radius_m: float = 0.58

    @property
    def nominal_mass_kg(self) -> float:
        return self.base_mass_kg + self.nominal_payload_kg


def load_motor_params_from_csv(csv_path: str | Path, config: AMRConfig | None = None) -> AMRConfig:
    """Optional CSV override hook for importing externally validated motor parameters.

    Expected CSV format (two columns):
        parameter,value
        rs_ohm_25c,0.072
        ld_h,0.00031
        ...
    """
    cfg = config if config is not None else AMRConfig()
    path = Path(csv_path)
    if not path.exists():
        raise FileNotFoundError(f"Parameter CSV not found: {path}")

    allowed: Dict[str, type] = {
        "rs_ohm_25c": float,
        "ld_h": float,
        "lq_h": float,
        "flux_linkage_wb": float,
        "pole_pairs": int,
        "max_phase_current_a": float,
        "max_motor_torque_nm": float,
        "iron_loss_kh": float,
        "iron_loss_ke": float,
        "gear_ratio": float,
        "gearbox_efficiency": float,
        "r0_ohm_25c": float,
        "nominal_capacity_ah": float,
    }

    with path.open("r", encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            key = (row.get("parameter") or "").strip()
            raw = (row.get("value") or "").strip()
            if key in allowed and raw:
                setattr(cfg, key, allowed[key](raw))
    return cfg
