"""ISO 3691-4 safety interlocks, thermal derating curve, E-Stop & ISA-18.2 alarm manager."""

from __future__ import annotations

from collections import deque
from typing import Deque, Dict, List


class SafetySupervisor:
    """PLC-style safety supervisor with latched E-Stop, thermal torque derating & alarm log."""

    def __init__(self) -> None:
        self.estop_latched = False
        self.derating_factor = 1.0  # [0.0, 1.0] torque multiplier
        self.safety_zone_active = False
        self.safety_speed_limit_mps = 2.6
        self.trip_active = False
        self._alarm_seq = 1
        self._active_codes: Dict[str, int] = {}
        self.alarms: Deque[dict] = deque(maxlen=60)

    def reset(self) -> None:
        self.estop_latched = False
        self.derating_factor = 1.0
        self.safety_zone_active = False
        self.safety_speed_limit_mps = 2.6
        self.trip_active = False
        self._active_codes.clear()
        self.alarms.clear()
        self._alarm_seq = 1

    def trigger_estop(self, sim_time_s: float) -> None:
        if not self.estop_latched:
            self.estop_latched = True
            self.trip_active = True
            self._raise("ESTOP_01", "CRITICAL", "Emergency Stop latched by operator (STO active)", sim_time_s)

    def reset_interlocks(self, sim_time_s: float, motor_temp_c: float, batt_temp_c: float) -> bool:
        if motor_temp_c >= 106.0 or batt_temp_c >= 56.0:
            self._raise("RST_BLK", "WARNING", "Interlock reset blocked: over-temperature active", sim_time_s)
            return False
        self.estop_latched = False
        self.trip_active = False
        self._active_codes.pop("ESTOP_01", None)
        self._active_codes.pop("TMP_TRIP", None)
        self._raise("SYS_RST", "INFO", "Safety interlocks reset; system ready", sim_time_s)
        return True

    def acknowledge(self, alarm_id: int | None = None) -> None:
        for a in self.alarms:
            if alarm_id is None or a["id"] == alarm_id:
                a["acked"] = True

    def _raise(self, code: str, severity: str, message: str, sim_time_s: float) -> None:
        # Avoid flooding duplicate active alarms
        if code in self._active_codes and severity != "INFO":
            return
        alarm = {
            "id": self._alarm_seq,
            "code": code,
            "severity": severity,  # INFO | WARNING | CRITICAL
            "message": message,
            "t_s": round(sim_time_s, 1),
            "acked": severity == "INFO",
        }
        self._alarm_seq += 1
        self.alarms.appendleft(alarm)
        if severity != "INFO":
            self._active_codes[code] = alarm["id"]

    def _clear(self, code: str) -> None:
        self._active_codes.pop(code, None)

    def evaluate(
        self,
        sim_time_s: float,
        motor_temp_c: float,
        batt_temp_c: float,
        soc_pct: float,
        fault_type: str,
        fault_severity: float,
        avoiding_dynamic: bool,
        in_qa_zone: bool,
    ) -> dict:
        # 1. Thermal power derating curve (linear throttle 82°C -> 108°C, trip at 110°C)
        if motor_temp_c >= 110.0 or batt_temp_c >= 58.0:
            self.derating_factor = 0.0
            self.trip_active = True
            self._raise("TMP_TRIP", "CRITICAL", f"Over-temp trip (Motor {motor_temp_c:.1f}°C / Batt {batt_temp_c:.1f}°C)", sim_time_s)
        elif motor_temp_c >= 82.0:
            frac = (motor_temp_c - 82.0) / (110.0 - 82.0)
            self.derating_factor = max(0.35, 1.0 - 0.65 * frac)
            self._raise("TMP_DERATE", "WARNING", f"Thermal torque derating active ({self.derating_factor*100:.0f}%)", sim_time_s)
        else:
            self.derating_factor = 1.0
            self._clear("TMP_DERATE")

        # 2. ISO 3691-4 safety zone speed cap near workers/forklifts or QA station
        if avoiding_dynamic:
            self.safety_zone_active = True
            self.safety_speed_limit_mps = 0.95
            self._raise("ISO_PROX", "WARNING", "ISO 3691-4 proximity zone: dynamic obstacle yield", sim_time_s)
        elif in_qa_zone:
            self.safety_zone_active = True
            self.safety_speed_limit_mps = 1.15
            self._clear("ISO_PROX")
        else:
            self.safety_zone_active = False
            self.safety_speed_limit_mps = 2.6
            self._clear("ISO_PROX")

        # 3. Battery & fault alarms
        if soc_pct < 25.0:
            self._raise("BAT_LOW", "WARNING", f"Low SOC ({soc_pct:.1f}%): routing to DC Fast-Charge Dock", sim_time_s)
        else:
            self._clear("BAT_LOW")

        if fault_type != "none" and fault_severity >= 0.45:
            self._raise("FLT_INJ", "WARNING", f"Active anomaly: {fault_type} ({fault_severity*100:.0f}%)", sim_time_s)
        else:
            self._clear("FLT_INJ")

        if self.estop_latched:
            self.derating_factor = 0.0
            self.trip_active = True

        return self.to_dict()

    def to_dict(self) -> dict:
        unacked = sum(1 for a in self.alarms if not a["acked"])
        return {
            "estop_latched": self.estop_latched,
            "trip_active": self.trip_active,
            "derating_pct": round(self.derating_factor * 100.0, 0),
            "safety_zone_active": self.safety_zone_active,
            "safety_speed_limit_mps": round(self.safety_speed_limit_mps, 2),
            "unacked_count": unacked,
            "alarms": list(self.alarms)[:20],
        }
