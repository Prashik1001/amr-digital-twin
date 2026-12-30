"""R&D Design of Experiments (DoE) sweep, Sensitivity Analysis & Pareto Front optimizer."""

from __future__ import annotations

import copy
from typing import Dict, List

import numpy as np

from .config import AMRConfig
from .engine import DigitalTwinEngine


def _is_dominated(pt: dict, others: List[dict]) -> bool:
    """Pareto dominance for minimizing both wh_per_km and trip_time_s."""
    for o in others:
        if o is pt:
            continue
        if o["wh_per_km"] <= pt["wh_per_km"] and o["trip_time_s"] <= pt["trip_time_s"]:
            if o["wh_per_km"] < pt["wh_per_km"] or o["trip_time_s"] < pt["trip_time_s"]:
                return True
    return False


def run_doe_sweep(
    preset: str = "grade_test",
    num_samples: int = 24,
    base_cfg: AMRConfig | None = None,
) -> dict:
    """Run a stratified Latin-style parameter sweep for R&D trade-off & sensitivity analysis."""
    n = max(12, min(48, int(num_samples)))
    rng = np.random.default_rng(2026)
    base = base_cfg if base_cfg is not None else AMRConfig()

    controllers = ["pid", "eco_mpc", "ppo_rl"]
    rows: List[dict] = []

    for i in range(n):
        cfg = copy.deepcopy(base)
        payload_kg = float(rng.uniform(20.0, 140.0))
        gear_ratio = float(rng.uniform(9.5, 15.5))
        c_roll = float(rng.uniform(0.012, 0.032))
        r0_ohm = float(rng.uniform(0.050, 0.130))
        ctrl = controllers[i % len(controllers)]

        cfg.nominal_payload_kg = payload_kg
        cfg.gear_ratio = gear_ratio
        cfg.rolling_resistance_coeff = c_roll
        cfg.r0_ohm_25c = r0_ohm

        eng = DigitalTwinEngine(config=cfg, preset=preset)
        eng.dynamic_enabled = False
        eng.auto_dock_enabled = False
        eng.production_loop = False
        eng.reset(controller_mode=ctrl)

        max_steps = int(70.0 / cfg.dt)
        for _ in range(max_steps):
            eng.step()
            if eng.arrived:
                break

        kpis = eng.last_telemetry["kpis"]
        rows.append(
            {
                "run_id": i + 1,
                "controller": ctrl,
                "payload_kg": round(payload_kg, 1),
                "gear_ratio": round(gear_ratio, 2),
                "c_roll": round(c_roll, 4),
                "r0_mohm": round(r0_ohm * 1000.0, 1),
                "wh_per_km": kpis["wh_per_km"],
                "trip_time_s": kpis["trip_time_s"],
                "regen_wh": kpis["energy_regen_wh"],
                "peak_motor_temp_c": kpis["peak_motor_temp_c"],
                "avg_efficiency_pct": kpis["avg_efficiency_pct"],
            }
        )

    # Mark Pareto-optimal design points (minimizing Wh/km and trip_time_s)
    for r in rows:
        r["pareto_optimal"] = not _is_dominated(r, rows)

    pareto_pts = sorted([r for r in rows if r["pareto_optimal"]], key=lambda d: d["trip_time_s"])

    # Standardized Pearson sensitivity coefficients wrt Wh/km
    y = np.array([r["wh_per_km"] for r in rows], dtype=np.float64)
    params: Dict[str, List[float]] = {
        "Payload Mass (kg)": [r["payload_kg"] for r in rows],
        "Rolling Coeff (Cr)": [r["c_roll"] for r in rows],
        "Gear Ratio (G)": [r["gear_ratio"] for r in rows],
        "Battery R0 (mΩ)": [r["r0_mohm"] for r in rows],
    }
    sensitivities = []
    for label, vals in params.items():
        x = np.array(vals, dtype=np.float64)
        if np.std(x) > 1e-9 and np.std(y) > 1e-9:
            corr = float(np.corrcoef(x, y)[0, 1])
        else:
            corr = 0.0
        sensitivities.append({"factor": label, "corr": round(corr, 3), "impact_pct": round(abs(corr) * 100.0, 1)})
    sensitivities.sort(key=lambda s: abs(s["corr"]), reverse=True)

    best_energy = min(rows, key=lambda r: r["wh_per_km"])
    return {
        "preset": preset,
        "num_runs": len(rows),
        "runs": rows,
        "pareto_front": pareto_pts,
        "sensitivities": sensitivities,
        "best_design": best_energy,
    }
