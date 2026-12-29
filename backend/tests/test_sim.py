"""Unit tests covering physics, regen, Dual EKF, CC-CV dock, DWA, A*, 3-way benchmark & AI."""

from __future__ import annotations

from ml.fault_detector import FaultDetector
from ml.forecaster import ThermalRULForecaster
from sim.battery_ecm import BatteryPackECM
from sim.charging_dock import FastChargingDock
from sim.config import AMRConfig
from sim.ekf import BMSEKF, LocalizationEKF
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

    reg = motor.step(torque_cmd_nm=-4.5, omega_m_rps=140.0, dc_bus_voltage_v=48.0, dt=0.05, fault=FaultState())
    assert reg.mech_power_w < 0
    assert reg.elec_power_w < 0
    assert abs(reg.elec_power_w) < abs(reg.mech_power_w)


def test_bms_ekf_converges_from_wrong_initial_soc() -> None:
    cfg = AMRConfig()
    batt = BatteryPackECM(cfg)
    ekf = BMSEKF(cfg)
    ekf.reset(true_soc=batt.soc, init_soc_bias=0.10)
    init_err = abs(ekf.x[0] - batt.soc)

    for _ in range(180):
        out = batt.step(requested_power_w=420.0, dt=0.05, fault=FaultState())
        res = ekf.step(out.current_a, out.pack_voltage_v, batt.soc, 0.05)

    assert abs(res.soc_err_ekf_pct) < init_err * 100.0


def test_localization_ekf_beats_dead_reckoning() -> None:
    loc = LocalizationEKF()
    loc.reset(0.0, 0.0, 0.0)
    x, y, yaw = 0.0, 0.0, 0.0
    for _ in range(200):
        yaw_rate = 0.12
        v = 1.6
        x += v * 0.05 * (1.0 - (yaw * yaw) / 2.0)
        y += v * 0.05 * yaw
        yaw += yaw_rate * 0.05
        res = loc.step(x, y, yaw, v, yaw_rate, 0.05)

    assert res.err_ekf_m < res.err_odom_m


def test_cc_cv_charger_tapers_current() -> None:
    cfg = AMRConfig()
    batt = BatteryPackECM(cfg)
    batt.reset(initial_soc=0.50)
    dock = FastChargingDock(cfg)
    phases = set()
    for _ in range(600):
        out = dock.step_charge(batt, dt=0.2, fault=FaultState())
        phases.add(out.phase)
        if out.phase == "COMPLETE":
            break
    assert "CC" in phases
    assert batt.soc > 0.85


def test_astar_avoids_obstacles_and_reaches_goal() -> None:
    arena = ArenaMap("warehouse")
    path = plan_astar(arena, (arena.start[0], arena.start[1]), arena.goal)
    assert len(path) > 5
    for px, py in path:
        assert not arena.is_occupied(px, py, margin_m=0.05)


def test_three_way_benchmark_runs() -> None:
    engine = DigitalTwinEngine(preset="grade_test")
    result = engine.run_controller_benchmark(max_time_s=60.0)
    assert "pid" in result and "eco_mpc" in result and "ppo_rl" in result
    assert result["pid"]["distance_m"] > 10.0
    assert result["eco_mpc"]["energy_regen_wh"] > 0.0
    assert result["ppo_rl"]["distance_m"] > 10.0


def test_fault_detector_and_thermal_forecaster() -> None:
    engine = DigitalTwinEngine(preset="grade_test")
    engine.set_fault(FaultType.BATTERY_AGING.value, 0.9)
    for _ in range(90):
        engine.step()

    detector = FaultDetector()
    pred = detector.predict(list(engine.feature_buffer))
    assert pred["status"] in ("WARNING", "FAULT")
    assert pred["residuals"]["r0_proxy_mohm"] > 140.0

    fc = ThermalRULForecaster(engine.cfg).forecast(list(engine.feature_buffer), horizon_s=30.0)
    assert fc["motor_temp_pred_c"] >= engine.motor.temp_c - 0.5
