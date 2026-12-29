"""Fault injection definitions and physical multiplier mappings."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Dict


class FaultType(str, Enum):
    NONE = "none"
    BATTERY_AGING = "battery_aging"
    WINDING_FAULT = "winding_fault"
    BRAKE_DRAG = "brake_drag"
    PAYLOAD_OVERLOAD = "payload_overload"
    SENSOR_DRIFT = "sensor_drift"


FAULT_LABELS: Dict[str, str] = {
    FaultType.NONE.value: "Nominal (Healthy)",
    FaultType.BATTERY_AGING.value: "Battery Aging (High R0)",
    FaultType.WINDING_FAULT.value: "Stator Winding Fault",
    FaultType.BRAKE_DRAG.value: "Mechanical Brake Drag",
    FaultType.PAYLOAD_OVERLOAD.value: "Payload Overload",
    FaultType.SENSOR_DRIFT.value: "Current/Speed Sensor Drift",
}


@dataclass
class FaultState:
    fault_type: FaultType = FaultType.NONE
    severity: float = 0.0  # normalized [0.0, 1.0]

    def normalized_severity(self) -> float:
        if self.fault_type == FaultType.NONE:
            return 0.0
        return max(0.0, min(1.0, float(self.severity)))

    def battery_r0_mult(self) -> float:
        s = self.normalized_severity()
        return 1.0 + 2.8 * s if self.fault_type == FaultType.BATTERY_AGING else 1.0

    def battery_soh(self) -> float:
        s = self.normalized_severity()
        return max(0.65, 1.0 - 0.30 * s) if self.fault_type == FaultType.BATTERY_AGING else 1.0

    def motor_rs_mult(self) -> float:
        s = self.normalized_severity()
        return 1.0 + 2.2 * s if self.fault_type == FaultType.WINDING_FAULT else 1.0

    def motor_extra_loss_w(self) -> float:
        s = self.normalized_severity()
        return 110.0 * s if self.fault_type == FaultType.WINDING_FAULT else 0.0

    def rolling_resistance_mult(self) -> float:
        s = self.normalized_severity()
        return 1.0 + 4.8 * s if self.fault_type == FaultType.BRAKE_DRAG else 1.0

    def extra_drag_force_n(self) -> float:
        s = self.normalized_severity()
        return 145.0 * s if self.fault_type == FaultType.BRAKE_DRAG else 0.0

    def extra_mass_kg(self) -> float:
        s = self.normalized_severity()
        return 220.0 * s if self.fault_type == FaultType.PAYLOAD_OVERLOAD else 0.0

    def sensor_current_bias_a(self) -> float:
        s = self.normalized_severity()
        return 8.5 * s if self.fault_type == FaultType.SENSOR_DRIFT else 0.0

    def sensor_speed_bias_mps(self) -> float:
        s = self.normalized_severity()
        return -0.28 * s if self.fault_type == FaultType.SENSOR_DRIFT else 0.0

    def sensor_noise_scale(self) -> float:
        s = self.normalized_severity()
        return 1.0 + 4.0 * s if self.fault_type == FaultType.SENSOR_DRIFT else 1.0

    def to_dict(self) -> dict:
        return {
            "fault_type": self.fault_type.value,
            "severity": round(self.normalized_severity(), 3),
            "label": FAULT_LABELS.get(self.fault_type.value, self.fault_type.value),
        }
