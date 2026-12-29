"""Autonomous DC Fast-Charging Dock with realistic CC-CV current taper & thermal model."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .battery_ecm import BatteryPackECM
from .config import AMRConfig
from .faults import FaultState


@dataclass
class ChargingOutput:
    active: bool
    phase: str  # "IDLE" | "CC" | "CV" | "COMPLETE"
    charge_current_a: float
    charge_power_kw: float
    pack_voltage_v: float
    soc_pct: float
    temp_c: float


class FastChargingDock:
    """Constant-Current / Constant-Voltage (CC-CV) fast-charger for the 13S Li-ion AMR pack."""

    def __init__(self, config: AMRConfig, x: float = 3.2, y: float = 19.8) -> None:
        self.cfg = config
        self.x = x
        self.y = y
        self.cc_current_a = 16.0  # ~1.3C fast charge for clear visual demo
        self.cv_voltage_v = config.cells_series * 4.16  # 54.08 V termination ceiling
        self.target_soc = 0.92
        self.cutoff_current_a = 1.6
        self.phase = "IDLE"

    def set_position(self, x: float, y: float) -> None:
        self.x = x
        self.y = y

    def step_charge(self, battery: BatteryPackECM, dt: float, fault: FaultState) -> ChargingOutput:
        """Apply one CC-CV fast-charge step directly into the BatteryPackECM."""
        ocv = battery.estimate_ocv()
        r0 = battery.effective_r0(fault)
        soh = fault.battery_soh()
        cap_c = self.cfg.nominal_capacity_ah * 3600.0 * soh

        if battery.soc >= self.target_soc:
            self.phase = "COMPLETE"
            return ChargingOutput(False, "COMPLETE", 0.0, 0.0, ocv, battery.soc * 100.0, battery.temp_c)

        # Estimate voltage at full CC current
        v_at_cc = ocv + battery.v_rc + self.cc_current_a * r0
        if v_at_cc < self.cv_voltage_v:
            self.phase = "CC"
            i_chg = self.cc_current_a
        else:
            self.phase = "CV"
            i_chg = max(0.0, (self.cv_voltage_v - ocv - battery.v_rc) / max(1e-4, r0))
            i_chg = min(self.cc_current_a, i_chg)
            if i_chg <= self.cutoff_current_a:
                self.phase = "COMPLETE"
                return ChargingOutput(False, "COMPLETE", 0.0, 0.0, ocv, battery.soc * 100.0, battery.temp_c)

        # Signed current convention: negative = charging battery
        i_signed = -i_chg
        tau = max(0.1, self.cfg.r1_ohm * self.cfg.c1_f)
        alpha = math.exp(-dt / tau)
        battery.v_rc = battery.v_rc * alpha + i_signed * self.cfg.r1_ohm * (1.0 - alpha)
        v_term = min(self.cv_voltage_v + 0.15, ocv - battery.v_rc - i_signed * r0)

        # Accelerated demo charge visual step (3x time scale for charging readability while preserving physics ratios)
        battery.soc = min(self.target_soc, battery.soc + (i_chg * dt * 3.0) / cap_c)

        p_loss_w = (i_chg ** 2) * r0 + (battery.v_rc ** 2) / max(1e-6, self.cfg.r1_ohm)
        dtemp = (p_loss_w - (battery.temp_c - self.cfg.ambient_temp_c) / self.cfg.batt_r_th_kpw) / self.cfg.batt_c_th_jpk
        battery.temp_c = max(self.cfg.ambient_temp_c - 2.0, min(self.cfg.batt_temp_limit_c + 20.0, battery.temp_c + dtemp * dt))

        return ChargingOutput(
            active=True,
            phase=self.phase,
            charge_current_a=round(i_chg, 2),
            charge_power_kw=round((v_term * i_chg) / 1000.0, 3),
            pack_voltage_v=round(v_term, 2),
            soc_pct=round(battery.soc * 100.0, 2),
            temp_c=round(battery.temp_c, 2),
        )

    def to_dict(self) -> dict:
        return {
            "x": round(self.x, 2),
            "y": round(self.y, 2),
            "phase": self.phase,
            "cc_current_a": self.cc_current_a,
            "cv_voltage_v": round(self.cv_voltage_v, 2),
            "target_soc_pct": round(self.target_soc * 100.0, 0),
        }
