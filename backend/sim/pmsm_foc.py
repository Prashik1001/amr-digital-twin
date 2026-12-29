"""PMSM dq-axis Field-Oriented Control (FOC) traction drive model with losses & regen."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .config import AMRConfig
from .faults import FaultState


@dataclass
class MotorOutput:
    torque_nm: float
    omega_m_rps: float
    rpm: float
    id_a: float
    iq_a: float
    i_rms_a: float
    vd_v: float
    vq_v: float
    elec_power_w: float  # +motoring from DC bus, -regenerating into DC bus
    mech_power_w: float
    copper_loss_w: float
    iron_loss_w: float
    inverter_loss_w: float
    total_loss_w: float
    efficiency_pct: float
    temp_c: float
    rs_eff_ohm: float


class PMSMDriveFOC:
    """Interior/Surface PMSM steady-state FOC model with MTPA + voltage/current saturation."""

    def __init__(self, config: AMRConfig) -> None:
        self.cfg = config
        self.temp_c = config.ambient_temp_c

    def reset(self) -> None:
        self.temp_c = self.cfg.ambient_temp_c

    def effective_rs(self, fault: FaultState) -> float:
        temp_scale = 1.0 + self.cfg.cu_temp_coeff * (self.temp_c - 25.0)
        return self.cfg.rs_ohm_25c * max(0.85, temp_scale) * fault.motor_rs_mult()

    def step(
        self,
        torque_cmd_nm: float,
        omega_m_rps: float,
        dc_bus_voltage_v: float,
        dt: float,
        fault: FaultState,
    ) -> MotorOutput:
        c = self.cfg
        rs = self.effective_rs(fault)
        omega_m = max(-c.max_motor_omega_rps, min(c.max_motor_omega_rps, omega_m_rps))
        omega_e = c.pole_pairs * omega_m
        freq_e = abs(omega_e) / (2.0 * math.pi)

        # Saturate commanded shaft torque
        torque_lim = c.max_motor_torque_nm
        t_cmd = max(-torque_lim, min(torque_lim, torque_cmd_nm))

        # Initial iq from torque constant Kt = 1.5 * p * lambda_m
        kt = 1.5 * c.pole_pairs * c.flux_linkage_wb
        iq = t_cmd / max(1e-6, kt)

        # MTPA id approximation for IPMSM (mild negative id increases torque/A)
        d_l = c.ld_h - c.lq_h
        if abs(d_l) > 1e-7 and abs(iq) > 1.0:
            id_a = (-c.flux_linkage_wb + math.sqrt(c.flux_linkage_wb ** 2 + 4.0 * (d_l ** 2) * (iq ** 2))) / (
                2.0 * d_l
            )
            id_a = max(-0.45 * c.max_phase_current_a, min(0.0, id_a))
        else:
            id_a = 0.0

        # Current circle limit
        i_mag = math.hypot(id_a, iq)
        if i_mag > c.max_phase_current_a:
            scale = c.max_phase_current_a / i_mag
            id_a *= scale
            iq *= scale

        # Compute dq voltages
        vd = rs * id_a - omega_e * c.lq_h * iq
        vq = rs * iq + omega_e * (c.ld_h * id_a + c.flux_linkage_wb)

        # Voltage ellipse (SVPWM linear limit = V_dc / sqrt(3))
        v_max = max(12.0, dc_bus_voltage_v / math.sqrt(3.0))
        v_mag = math.hypot(vd, vq)
        if v_mag > v_max:
            # Simple field-weakening nudge + voltage scaling
            fw_ratio = min(1.0, (v_mag - v_max) / max(1.0, v_max))
            id_a = max(-0.55 * c.max_phase_current_a, id_a - 18.0 * fw_ratio)
            vd = rs * id_a - omega_e * c.lq_h * iq
            vq = rs * iq + omega_e * (c.ld_h * id_a + c.flux_linkage_wb)
            v_mag2 = math.hypot(vd, vq)
            if v_mag2 > v_max:
                s = v_max / v_mag2
                iq *= s
                vd = rs * id_a - omega_e * c.lq_h * iq
                vq = rs * iq + omega_e * (c.ld_h * id_a + c.flux_linkage_wb)

        # Electromagnetic torque
        torque_e = 1.5 * c.pole_pairs * (c.flux_linkage_wb * iq + (c.ld_h - c.lq_h) * id_a * iq)

        # Optional slight torque loss under stator winding fault
        if fault.fault_type.value == "winding_fault":
            ripple_scale = 1.0 - 0.14 * fault.normalized_severity()
            torque_e *= ripple_scale

        i_rms = math.hypot(id_a, iq) / math.sqrt(2.0)
        copper_loss_w = 3.0 * (i_rms ** 2) * rs
        iron_loss_w = c.iron_loss_kh * freq_e + c.iron_loss_ke * (freq_e ** 2)
        inverter_loss_w = (c.inverter_base_loss_w if abs(omega_m) > 0.2 or i_rms > 0.5 else 2.0) + (
            3.0 * (i_rms ** 2) * c.inverter_r_on_ohm
        )
        fault_loss_w = fault.motor_extra_loss_w() * (0.35 + 0.65 * min(1.0, i_rms / 25.0))

        mech_power_w = torque_e * omega_m
        internal_loss_w = copper_loss_w + iron_loss_w + fault_loss_w
        total_loss_w = internal_loss_w + inverter_loss_w

        # DC bus power: positive = drawn from battery, negative = regen into battery
        elec_power_w = mech_power_w + total_loss_w

        # Efficiency calculation (valid for both motoring and regeneration)
        if mech_power_w > 10.0 and elec_power_w > 1.0:
            eff_pct = max(0.0, min(98.5, 100.0 * mech_power_w / elec_power_w))
        elif mech_power_w < -10.0 and elec_power_w < 0.0:
            eff_pct = max(0.0, min(96.0, 100.0 * abs(elec_power_w) / abs(mech_power_w)))
        else:
            eff_pct = 0.0 if abs(mech_power_w) < 1.0 else 50.0

        # Winding lumped thermal model (motor losses heat winding; inverter cooled separately)
        heat_w = internal_loss_w + 0.15 * inverter_loss_w
        dtemp = (heat_w - (self.temp_c - c.ambient_temp_c) / c.motor_r_th_kpw) / c.motor_c_th_jpk
        self.temp_c = max(c.ambient_temp_c - 2.0, min(c.motor_temp_limit_c + 35.0, self.temp_c + dtemp * dt))

        return MotorOutput(
            torque_nm=torque_e,
            omega_m_rps=omega_m,
            rpm=omega_m * 60.0 / (2.0 * math.pi),
            id_a=id_a,
            iq_a=iq,
            i_rms_a=i_rms,
            vd_v=vd,
            vq_v=vq,
            elec_power_w=elec_power_w,
            mech_power_w=mech_power_w,
            copper_loss_w=copper_loss_w,
            iron_loss_w=iron_loss_w,
            inverter_loss_w=inverter_loss_w,
            total_loss_w=total_loss_w,
            efficiency_pct=eff_pct,
            temp_c=self.temp_c,
            rs_eff_ohm=rs,
        )
