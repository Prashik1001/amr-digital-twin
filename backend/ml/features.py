"""Physics-informed feature extraction from sliding telemetry windows."""

from __future__ import annotations

from typing import Dict, List, Sequence

import numpy as np

FEATURE_NAMES: List[str] = [
    "mean_force_residual_n",
    "force_residual_per_accel",
    "mean_r0_proxy_ohm",
    "mean_rs_proxy_ohm",
    "mean_power_mismatch_w",
    "mean_current_bias_a",
    "std_current_a",
    "std_voltage_v",
    "std_speed_mps",
    "motor_temp_slope_cps",
    "mean_eff_proxy",
    "mean_speed_mps",
    "mean_abs_grade_deg",
]


def extract_window_features(window: Sequence[Dict[str, float]]) -> np.ndarray:
    """Compute a 13-element physics-residual feature vector from a telemetry window."""
    if not window:
        return np.zeros(len(FEATURE_NAMES), dtype=np.float64)

    t = np.array([w["t"] for w in window], dtype=np.float64)
    v_meas = np.array([w["v_meas"] for w in window], dtype=np.float64)
    a = np.array([w["a"] for w in window], dtype=np.float64)
    grade = np.array([w["grade_deg"] for w in window], dtype=np.float64)
    torque = np.array([w["torque_nm"] for w in window], dtype=np.float64)
    i_rms = np.array([w["i_rms_a"] for w in window], dtype=np.float64)
    p_cu = np.array([w["copper_loss_w"] for w in window], dtype=np.float64)
    m_temp = np.array([w["motor_temp_c"] for w in window], dtype=np.float64)
    pack_v = np.array([w["pack_v"] for w in window], dtype=np.float64)
    ocv_v = np.array([w["ocv_v"] for w in window], dtype=np.float64)
    batt_i = np.array([w["batt_i"] for w in window], dtype=np.float64)
    f_act = np.array([w["f_actual_n"] for w in window], dtype=np.float64)
    f_nom = np.array([w["f_nom_n"] for w in window], dtype=np.float64)
    p_elec = np.array([w["elec_power_w"] for w in window], dtype=np.float64)
    p_mech = np.array([w["mech_power_w"] for w in window], dtype=np.float64)

    # 1. Traction force residual (catches brake drag & payload overload)
    f_res = f_act - f_nom
    mean_f_res = float(np.mean(f_res))

    # Ratio of force residual to combined inertial + gravity excitation (distinguishes mass overload vs constant drag)
    exc = a + 9.81 * np.sin(np.radians(grade))
    valid_exc = np.abs(exc) > 0.25
    force_res_per_exc = float(np.median(f_res[valid_exc] / exc[valid_exc])) if np.any(valid_exc) else 0.0
    force_res_per_exc = float(np.clip(force_res_per_exc, -100.0, 400.0))

    # 2. Effective battery resistance proxy (catches battery aging)
    valid_i = np.abs(batt_i) > 3.5
    if np.any(valid_i):
        r0_samples = (ocv_v[valid_i] - pack_v[valid_i]) / batt_i[valid_i]
        mean_r0_proxy = float(np.clip(np.median(r0_samples), 0.0, 0.8))
    else:
        mean_r0_proxy = 0.09

    # 3. Effective stator resistance proxy (catches winding fault)
    valid_ir = i_rms > 2.5
    if np.any(valid_ir):
        rs_samples = p_cu[valid_ir] / (3.0 * (i_rms[valid_ir] ** 2))
        mean_rs_proxy = float(np.clip(np.median(rs_samples), 0.0, 0.6))
    else:
        mean_rs_proxy = 0.068

    # 4. Measured DC power vs motor electrical power mismatch (catches current sensor drift)
    p_meas_bus = pack_v * batt_i
    p_mismatch = p_meas_bus - p_elec
    mean_p_mismatch = float(np.mean(p_mismatch))

    # 5. Current bias proxy: measured current minus expected current from motor power
    i_expected = p_elec / np.maximum(pack_v, 35.0)
    mean_i_bias = float(np.mean(batt_i - i_expected))

    # 6. Signal dispersion (catches sensor noise/drift)
    std_i = float(np.std(np.diff(batt_i))) if len(batt_i) > 2 else 0.0
    std_v = float(np.std(np.diff(pack_v))) if len(pack_v) > 2 else 0.0
    std_spd = float(np.std(np.diff(v_meas))) if len(v_meas) > 2 else 0.0

    # 7. Motor thermal slope [°C/s]
    dt_span = float(t[-1] - t[0]) if len(t) > 1 else 0.0
    m_slope = float((m_temp[-1] - m_temp[0]) / dt_span) if dt_span > 0.1 else 0.0

    # 8. Efficiency proxy & operating context
    valid_p = (p_mech > 30.0) & (p_elec > 10.0)
    mean_eff = float(np.mean(np.clip(p_mech[valid_p] / p_elec[valid_p], 0.0, 1.0))) if np.any(valid_p) else 0.78
    mean_speed = float(np.mean(v_meas))
    mean_abs_grade = float(np.mean(np.abs(grade)))

    return np.array(
        [
            mean_f_res,
            force_res_per_exc,
            mean_r0_proxy,
            mean_rs_proxy,
            mean_p_mismatch,
            mean_i_bias,
            std_i,
            std_v,
            std_spd,
            m_slope,
            mean_eff,
            mean_speed,
            mean_abs_grade,
        ],
        dtype=np.float64,
    )
