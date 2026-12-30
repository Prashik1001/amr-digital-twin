"""Smart Factory Workcell OEE, Takt/Cycle Time & Statistical Process Control (SPC) module."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Deque, Dict, List, Tuple


@dataclass
class WorkcellStation:
    id: str
    label: str
    x: float
    y: float
    dwell_s: float
    kind: str  # "load" | "qa" | "dispatch"

    def to_dict(self) -> dict:
        return {
            "id": self.id,
            "label": self.label,
            "x": round(self.x, 2),
            "y": round(self.y, 2),
            "dwell_s": self.dwell_s,
            "kind": self.kind,
        }


def build_workcell_stations(preset_name: str) -> List[WorkcellStation]:
    if preset_name == "warehouse":
        return [
            WorkcellStation("cnc", "CNC LOAD", 3.0, 4.5, 1.5, "load"),
            WorkcellStation("qa", "QA INSPECT", 20.0, 10.0, 1.2, "qa"),
            WorkcellStation("ship", "DISPATCH", 36.5, 19.5, 1.5, "dispatch"),
        ]
    if preset_name == "grade_test":
        return [
            WorkcellStation("cnc", "LINE A", 3.0, 12.0, 1.5, "load"),
            WorkcellStation("qa", "TEST BAY", 20.0, 10.2, 1.2, "qa"),
            WorkcellStation("ship", "PACKING", 37.0, 12.0, 1.5, "dispatch"),
        ]
    return [
        WorkcellStation("cnc", "PRESS", 3.0, 12.0, 1.5, "load"),
        WorkcellStation("qa", "QC GATE", 19.0, 15.0, 1.2, "qa"),
        WorkcellStation("ship", "OUTBOUND", 36.8, 12.0, 1.5, "dispatch"),
    ]


class ProductionTracker:
    """Computes live Availability, Performance, Quality, OEE, Takt compliance & SPC ±3σ limits."""

    def __init__(self, takt_time_s: float = 34.0) -> None:
        self.takt_time_s = takt_time_s
        self.ideal_cycle_s = 28.0
        self.stations: List[WorkcellStation] = []
        self.current_station_idx = 0
        self.total_cycles = 0
        self.good_units = 0
        self.rework_units = 0

        self.planned_time_s = 0.0
        self.run_time_s = 0.0
        self.downtime_s = 0.0

        self._cycle_start_t = 0.0
        self._cycle_start_wh = 0.0
        self.cycle_history: Deque[dict] = deque(maxlen=40)
        self.spc_violations = 0

    def reset(self, preset_name: str) -> None:
        self.stations = build_workcell_stations(preset_name)
        self.current_station_idx = 0
        self.total_cycles = 0
        self.good_units = 0
        self.rework_units = 0
        self.planned_time_s = 0.0
        self.run_time_s = 0.0
        self.downtime_s = 0.0
        self._cycle_start_t = 0.0
        self._cycle_start_wh = 0.0
        self.cycle_history.clear()
        self.spc_violations = 0

    def tick(self, dt: float, is_running: bool, is_stopped_fault: bool, is_charging: bool) -> None:
        self.planned_time_s += dt
        if is_stopped_fault or not is_running:
            self.downtime_s += dt
        elif is_charging:
            # Planned charging counts as slight availability dip for realistic plant metrics
            self.downtime_s += dt * 0.5
        else:
            self.run_time_s += dt

    def record_cycle(
        self,
        sim_time_s: float,
        net_energy_wh: float,
        peak_motor_temp_c: float,
        fault_active: bool,
        tracking_err_rms_m: float,
    ) -> dict:
        cycle_time_s = max(1.0, sim_time_s - self._cycle_start_t)
        wh_per_unit = max(0.1, net_energy_wh - self._cycle_start_wh)
        self._cycle_start_t = sim_time_s
        self._cycle_start_wh = net_energy_wh

        self.total_cycles += 1
        # Simulate realistic part quality rule (severe fault or excessive vibration/tracking error triggers QA rework)
        qa_pass = not (fault_active and tracking_err_rms_m > 0.45) and peak_motor_temp_c < 105.0
        if qa_pass:
            self.good_units += 1
        else:
            self.rework_units += 1

        # Evaluate SPC 3-sigma drift after >= 3 completed cycles
        ooc = False
        stats = self._spc_stats()
        if stats["count"] >= 3 and stats["sigma"] > 0.05:
            if cycle_time_s > stats["ucl"] or cycle_time_s < stats["lcl"]:
                ooc = True
                self.spc_violations += 1

        entry = {
            "cycle": self.total_cycles,
            "t_end_s": round(sim_time_s, 1),
            "cycle_time_s": round(cycle_time_s, 2),
            "wh_per_unit": round(wh_per_unit, 2),
            "peak_temp_c": round(peak_motor_temp_c, 1),
            "qa_pass": qa_pass,
            "out_of_control": ooc,
        }
        self.cycle_history.append(entry)
        return entry

    def _spc_stats(self) -> Dict[str, float]:
        if not self.cycle_history:
            return {"count": 0, "mean": self.ideal_cycle_s, "sigma": 0.0, "ucl": self.takt_time_s, "lcl": 10.0}
        vals = [c["cycle_time_s"] for c in self.cycle_history]
        n = len(vals)
        mean = sum(vals) / n
        var = sum((v - mean) ** 2 for v in vals) / max(1, n - 1)
        sigma = math.sqrt(max(0.0, var))
        # Use engineering baseline spread when sample count is small
        eff_sigma = sigma if n >= 3 and sigma > 0.1 else max(0.8, mean * 0.08)
        return {
            "count": n,
            "mean": round(mean, 2),
            "sigma": round(sigma, 2),
            "ucl": round(mean + 3.0 * eff_sigma, 2),
            "lcl": round(max(0.0, mean - 3.0 * eff_sigma), 2),
        }

    def snapshot(self, current_net_wh: float, current_time_s: float) -> dict:
        avail = self.run_time_s / max(1.0, self.planned_time_s)
        avail = max(0.0, min(1.0, avail))

        if self.total_cycles > 0 and self.run_time_s > 1.0:
            perf = (self.ideal_cycle_s * self.total_cycles) / self.run_time_s
            perf = max(0.25, min(1.0, perf))
            qual = self.good_units / max(1, self.total_cycles)
            throughput_uph = (self.total_cycles / max(1.0, current_time_s)) * 3600.0
            avg_wh_unit = current_net_wh / max(1, self.total_cycles)
            avg_cycle_s = sum(c["cycle_time_s"] for c in self.cycle_history) / max(1, len(self.cycle_history))
        else:
            perf = 0.94 if self.run_time_s > 1.0 else 1.0
            qual = 1.0
            throughput_uph = 0.0
            avg_wh_unit = current_net_wh
            avg_cycle_s = current_time_s

        oee = avail * perf * qual * 100.0
        spc = self._spc_stats()
        mtbf_min = ((self.run_time_s / 60.0) / max(1, self.rework_units + self.spc_violations))

        return {
            "availability_pct": round(avail * 100.0, 1),
            "performance_pct": round(perf * 100.0, 1),
            "quality_pct": round(qual * 100.0, 1),
            "oee_pct": round(oee, 1),
            "takt_time_s": self.takt_time_s,
            "avg_cycle_s": round(avg_cycle_s, 1),
            "takt_compliant": bool(avg_cycle_s <= self.takt_time_s or self.total_cycles == 0),
            "total_cycles": self.total_cycles,
            "good_units": self.good_units,
            "rework_units": self.rework_units,
            "throughput_uph": round(throughput_uph, 1),
            "avg_wh_per_unit": round(avg_wh_unit, 2),
            "downtime_s": round(self.downtime_s, 1),
            "mtbf_min": round(mtbf_min, 2),
            "spc_violations": self.spc_violations,
            "spc": spc,
            "cycles": list(self.cycle_history),
            "stations": [s.to_dict() for s in self.stations],
        }
