"""1-RC Thevenin Li-ion battery pack ECM with SOC, SOH, regen limits, and thermal ODE."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .config import AMRConfig
from .faults import FaultState


def _cell_ocv_v(soc: float) -> float:
    """Smooth empirical NMC Li-ion open-circuit voltage curve per cell (3.0V - 4.18V)."""
    s = max(0.0, min(1.0, soc))
    return (
        3.20
        + 0.85 * s
        - 0.24 * math.exp(-16.0 * s)
        + 0.16 * (s ** 4)
        - 0.03 * math.exp(-12.0 * (1.0 - s))
    )


@dataclass
class BatteryOutput:
    pack_voltage_v: float
    ocv_v: float
    current_a: float  # positive = discharge, negative = regen charge
    power_kw: float
    soc: float
    soh: float
    temp_c: float
    r0_eff_ohm: float
    v_rc_v: float
    loss_w: float
    regen_clamped: bool


class BatteryPackECM:
    def __init__(self, config: AMRConfig) -> None:
        self.cfg = config
        self.soc = config.initial_soc
        self.v_rc = 0.0
        self.temp_c = config.ambient_temp_c
        self.energy_discharged_wh = 0.0
        self.energy_regen_wh = 0.0

    def reset(self, initial_soc: float | None = None) -> None:
        self.soc = self.cfg.initial_soc if initial_soc is None else max(0.05, min(1.0, initial_soc))
        self.v_rc = 0.0
        self.temp_c = self.cfg.ambient_temp_c
        self.energy_discharged_wh = 0.0
        self.energy_regen_wh = 0.0

    def estimate_ocv(self) -> float:
        return self.cfg.cells_series * _cell_ocv_v(self.soc)

    def effective_r0(self, fault: FaultState) -> float:
        # Mild Arrhenius-like increase when cold
        temp_factor = math.exp(0.018 * (25.0 - self.temp_c))
        temp_factor = max(0.82, min(1.9, temp_factor))
        return self.cfg.r0_ohm_25c * temp_factor * fault.battery_r0_mult()

    def step(self, requested_power_w: float, dt: float, fault: FaultState) -> BatteryOutput:
        """Advance battery ECM by dt given requested DC bus power (+discharge, -regen)."""
        ocv = self.estimate_ocv()
        r0 = self.effective_r0(fault)
        soh = fault.battery_soh()
        cap_c = self.cfg.nominal_capacity_ah * 3600.0 * soh

        # Approximate steady terminal voltage for current solve:
        # P = (ocv - v_rc - I*r0) * I  =>  r0*I^2 - v_eq*I + P = 0
        v_eq = max(self.cfg.min_pack_voltage_v * 0.85, ocv - self.v_rc)
        disc = max(0.0, v_eq * v_eq - 4.0 * r0 * requested_power_w)
        current_a = (v_eq - math.sqrt(disc)) / (2.0 * r0)

        regen_clamped = False
        if current_a < 0.0 and self.soc >= self.cfg.regen_soc_cutoff:
            current_a = 0.0
            regen_clamped = True
        elif current_a < -self.cfg.max_charge_current_a:
            current_a = -self.cfg.max_charge_current_a
            regen_clamped = True
        elif current_a > self.cfg.max_discharge_current_a:
            current_a = self.cfg.max_discharge_current_a

        # Update 1-RC polarization voltage (exact exponential integration)
        tau = max(0.1, self.cfg.r1_ohm * self.cfg.c1_f)
        alpha = math.exp(-dt / tau)
        self.v_rc = self.v_rc * alpha + current_a * self.cfg.r1_ohm * (1.0 - alpha)

        v_term = ocv - self.v_rc - current_a * r0
        v_term = max(self.cfg.min_pack_voltage_v * 0.8, min(self.cfg.cells_series * 4.25, v_term))

        # Coulomb counting SOC update
        self.soc = max(0.02, min(1.0, self.soc - (current_a * dt) / cap_c))

        # Losses and thermal ODE
        p_loss_w = (current_a * current_a) * r0 + (self.v_rc * self.v_rc) / max(1e-6, self.cfg.r1_ohm)
        dtemp = (p_loss_w - (self.temp_c - self.cfg.ambient_temp_c) / self.cfg.batt_r_th_kpw) / self.cfg.batt_c_th_jpk
        self.temp_c = max(self.cfg.ambient_temp_c - 2.0, min(self.cfg.batt_temp_limit_c + 20.0, self.temp_c + dtemp * dt))

        actual_power_w = v_term * current_a
        dt_h = dt / 3600.0
        if actual_power_w >= 0.0:
            self.energy_discharged_wh += actual_power_w * dt_h
        else:
            self.energy_regen_wh += (-actual_power_w) * dt_h

        return BatteryOutput(
            pack_voltage_v=v_term,
            ocv_v=ocv,
            current_a=current_a,
            power_kw=actual_power_w / 1000.0,
            soc=self.soc,
            soh=soh,
            temp_c=self.temp_c,
            r0_eff_ohm=r0,
            v_rc_v=self.v_rc,
            loss_w=p_loss_w,
            regen_clamped=regen_clamped,
        )
