"""Physics, electrical regen, navigation, fault-residual, and benchmark unit tests."""

from __future__ import annotations

from ml.fault_detector import FaultDetector
from sim.battery_ecm import BatteryPackECM
from sim.config import AMRConfig
from sim.engine import DigitalTwinEngine
from sim.faults import FaultState, FaultType
from sim.lidar_map import ArenaMap
from sim.pmsm_foc import PMSMDriveFOC
from sim.planner import plan_astar


def test_battery_discharge_and_regen_sign() -> None:
    cfg = AMRConfig()
    batt = BatteryPackECM(cfg)
    ocv = batt.estimate_ocv()

    dis = batt.step(requested_power_w=600.0, dt=0.1, fault=FaultState())
    assert dis.current_a > 0
    assert dis.pack_voltage_v < ocv
    assert batt.energy_discharged_wh > 0

    soc_before_regen = batt.soc
    reg = batt.step(requested_power_w=-450.0, dt=0.2, fault=FaultState())
    assert reg.current_a < 0
    assert batt.energy_regen_wh > 0
    assert batt.soc > soc_before_regen


def test_pmsm_regen_power_balance() -> None:
    cfg = AMRConfig()
    motor = PMSMDriveFOC(cfg)

    mot = motor.step(torque_cmd_nm=5.0, omega_m_rps=120.0, dc_bus_voltage_v=48.0, dt=0.05, fault=FaultState())
    assert mot.mech_power_w > 0
    assert mot.elec_power_w > mot.mech_power_w
    assert 0.0 < mot.efficiency_pct <= 98.5

    reg = motor.step(torque_cmd_nm=-4.5, omega_m_rps=140.0, dc_bus_voltage_v=48.0, dt=0.05, fault=FaultState())
    assert reg.mech_power_w < 0
    assert reg.elec_power_w < 0
    assert abs(reg.elec_power_w) < abs(reg.mech_power_w)


def test_astar_avoids_obstacles_and_reaches_goal() -> None:
    arena = ArenaMap("warehouse")
    path = plan_astar(arena, (arena.start[0], arena.start[1]), arena.goal)
    assert len(path) > 5
    for px, py in path:
        assert not arena.is_occupied(px, py, margin_m=0.05)


def test_eco_mpc_vs_pid_benchmark_runs() -> None:
    engine = DigitalTwinEngine(preset="grade_test")
    result = engine.run_controller_benchmark(max_time_s=60.0)
    assert "pid" in result and "eco_mpc" in result
    assert result["pid"]["distance_m"] > 10.0
    assert result["eco_mpc"]["distance_m"] > 10.0
    assert result["eco_mpc"]["energy_regen_wh"] > 0.0


def test_fault_detector_flags_battery_aging() -> None:
    engine = DigitalTwinEngine(preset="grade_test")
    engine.set_fault(FaultType.BATTERY_AGING.value, 0.9)
    for _ in range(90):
        engine.step()

    detector = FaultDetector()
    pred = detector.predict(list(engine.feature_buffer))
    assert pred["status"] in ("WARNING", "FAULT")
    assert pred["residuals"]["r0_proxy_mohm"] > 140.0
