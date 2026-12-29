"""Coupled multi-domain AMR / Traction-Drive Digital Twin simulation package."""

from .config import AMRConfig, load_motor_params_from_csv
from .engine import DigitalTwinEngine
from .faults import FaultState, FaultType

__all__ = [
    "AMRConfig",
    "DigitalTwinEngine",
    "FaultState",
    "FaultType",
    "load_motor_params_from_csv",
]
