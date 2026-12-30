"""Coupled closed-loop AMR Digital Twin engine with Dual EKF, DWA, CC-CV Dock & 3-way Benchmark."""

from __future__ import annotations

import math
from collections import deque
from typing import Deque, List, Optional, Tuple

import numpy as np

from .battery_ecm import BatteryPackECM
from .charging_dock import ChargingOutput, FastChargingDock
from .config import AMRConfig
from .dynamic_obstacles import DynamicObstacle, build_dynamic_obstacles
from .dynamics import VehicleState, compute_traction_demand, integrate_vehicle_state
from .ekf import BMSEKF, LocalizationEKF
from .faults import FaultState, FaultType
from .lidar_map import ArenaMap
from .pmsm_foc import PMSMDriveFOC
from .planner import PathController, plan_astar
from .production import ProductionTracker
from .safety import SafetySupervisor


class DigitalTwinEngine:
    def __init__(self, config: Optional[AMRConfig] = None, preset: str = "warehouse") -> None:
        self.cfg = config if config is not None else AMRConfig()
        self.arena = ArenaMap(preset_name=preset)
        self.battery = BatteryPackECM(self.cfg)
        self.motor = PMSMDriveFOC(self.cfg)
        self.controller = PathController(self.cfg)
        self.bms_ekf = BMSEKF(self.cfg)
        self.loc_ekf = LocalizationEKF()
        self.dock = FastChargingDock(self.cfg, x=3.2, y=19.8)
        self.production = ProductionTracker(takt_time_s=34.0)
        self.safety = SafetySupervisor()
        self.fault = FaultState(FaultType.NONE, 0.0)
        self.state = VehicleState()
        self.rng = np.random.default_rng(42)

        self.production_loop = True
        self.dynamic_enabled = True
        self.dynamic_obstacles: List[DynamicObstacle] = []
        self.mission_state = "NAVIGATE"  # NAVIGATE | AVOID | RETURN_TO_DOCK | CC_CV_CHARGE | ESTOP | ARRIVED
        self.saved_goal: Tuple[float, float] = self.arena.goal
        self.auto_dock_enabled = True
        self.telemetry_log: Deque[dict] = deque(maxlen=1200)

        self.path: List[Tuple[float, float]] = []
        self.trail: Deque[dict] = deque(maxlen=480)
        self.odom_trail: Deque[List[float]] = deque(maxlen=220)
        self.ekf_trail: Deque[List[float]] = deque(maxlen=220)
        self.lidar_ranges: List[float] = []
        self.lidar_points: List[List[float]] = []

        self.running = True
        self.arrived = False
        self.sim_time_s = 0.0
        self.speed_multiplier = 1
        self.step_count = 0

        self.peak_motor_temp_c = self.cfg.ambient_temp_c
        self.peak_batt_temp_c = self.cfg.ambient_temp_c
        self.peak_power_kw = 0.0
        self.tracking_err_sq_sum = 0.0
        self.eff_sum = 0.0
        self.eff_samples = 0

        self.last_charge: Optional[ChargingOutput] = None
        self.last_telemetry: dict = {}
        self.feature_buffer: Deque[dict] = deque(maxlen=36)
        self.reset(preset=preset)

    def _dock_position_for_preset(self, preset_name: str) -> Tuple[float, float]:
        if preset_name == "grade_test":
            return (3.4, 20.0)
        if preset_name == "slalom":
            return (3.4, 4.2)
        return (3.4, 19.8)

    def reset(
        self,
        preset: Optional[str] = None,
        controller_mode: Optional[str] = None,
        keep_fault: bool = False,
        keep_edits: bool = False,
    ) -> None:
        if preset is not None and (preset != self.arena.preset_name or not keep_edits):
            self.arena.load_preset(preset)

        dx, dy = self._dock_position_for_preset(self.arena.preset_name)
        self.dock.set_position(dx, dy)
        self.dock.phase = "IDLE"
        self.last_charge = None

        sx, sy, syaw = self.arena.start
        self.state = VehicleState(x=sx, y=sy, yaw=syaw, v=0.0, a=0.0, yaw_rate=0.0, grade_deg=0.0, distance_m=0.0)
        self.battery.reset()
        self.motor.reset()
        self.controller.reset(mode=controller_mode)
        self.bms_ekf.reset(self.battery.soc, init_soc_bias=0.09)
        self.loc_ekf.reset(sx, sy, syaw)
        self.dynamic_obstacles = build_dynamic_obstacles(self.arena.preset_name)
        self.production.reset(self.arena.preset_name)
        self.safety.reset()
        self.telemetry_log.clear()

        if not keep_fault:
            self.fault = FaultState(FaultType.NONE, 0.0)

        self.saved_goal = self.arena.goal
        self.mission_state = "NAVIGATE"
        self.trail.clear()
        self.odom_trail.clear()
        self.ekf_trail.clear()
        self.feature_buffer.clear()
        self.sim_time_s = 0.0
        self.step_count = 0
        self.arrived = False
        self.peak_motor_temp_c = self.cfg.ambient_temp_c
        self.peak_batt_temp_c = self.cfg.ambient_temp_c
        self.peak_power_kw = 0.0
        self.tracking_err_sq_sum = 0.0
        self.eff_sum = 0.0
        self.eff_samples = 0

        self.replan()
        self.lidar_ranges, self.lidar_points = self.arena.scan_lidar(
            self.state.x, self.state.y, self.state.yaw, self.cfg.lidar_num_rays, self.cfg.lidar_max_range_m
        )
        self.last_telemetry = self._build_snapshot(
            torque_nm=0.0,
            id_a=0.0,
            iq_a=0.0,
            i_rms_a=0.0,
            vd_v=0.0,
            vq_v=0.0,
            motor_rpm=0.0,
            elec_power_w=0.0,
            mech_power_w=0.0,
            copper_loss_w=0.0,
            iron_loss_w=0.0,
            inverter_loss_w=0.0,
            eff_pct=0.0,
            rs_eff=self.cfg.rs_ohm_25c,
            pack_v=self.battery.estimate_ocv(),
            batt_i=0.0,
            r0_eff=self.cfg.r0_ohm_25c,
            tracking_err=0.0,
            f_req=0.0,
            f_grade=0.0,
            regen_clamped=False,
            avoiding_dynamic=False,
            ekf_bms={
                "soc_ekf_pct": round(self.bms_ekf.x[0] * 100.0, 2),
                "soc_coulomb_pct": round(self.bms_ekf.soc_coulomb * 100.0, 2),
                "soc_true_pct": round(self.battery.soc * 100.0, 2),
                "r0_ekf_mohm": round(self.bms_ekf.x[2] * 1000.0, 1),
                "soc_err_ekf_pct": round((self.bms_ekf.x[0] - self.battery.soc) * 100.0, 2),
                "soc_err_coulomb_pct": round((self.bms_ekf.soc_coulomb - self.battery.soc) * 100.0, 2),
                "v_innov_v": 0.0,
            },
            ekf_loc={
                "x_ekf": round(sx, 2),
                "y_ekf": round(sy, 2),
                "x_odom": round(sx, 2),
                "y_odom": round(sy, 2),
                "err_ekf_m": 0.0,
                "err_odom_m": 0.0,
                "sigma_pos_m": 0.2,
            },
        )

    def replan(self) -> None:
        self.path = plan_astar(self.arena, (self.state.x, self.state.y), self.arena.goal)
        if self.last_telemetry:
            self.last_telemetry["path"] = [[round(px, 2), round(py, 2)] for px, py in self.path]

    def set_goal(self, gx: float, gy: float) -> None:
        gx = max(1.2, min(self.arena.width_m - 1.2, gx))
        gy = max(1.2, min(self.arena.height_m - 1.2, gy))
        if not self.arena.is_occupied(gx, gy, margin_m=0.6):
            self.arena.goal = (gx, gy)
            self.saved_goal = (gx, gy)
            self.mission_state = "NAVIGATE"
            self.dock.phase = "IDLE"
            self.arrived = False
            self.replan()

    def send_to_dock(self) -> None:
        """Command AMR to navigate to the DC Fast-Charging Dock for CC-CV charging."""
        if self.mission_state not in ("RETURN_TO_DOCK", "CC_CV_CHARGE"):
            self.saved_goal = self.arena.goal
        self.arena.goal = (self.dock.x, self.dock.y)
        self.mission_state = "RETURN_TO_DOCK"
        self.arrived = False
        self.running = True
        self.replan()

    def trigger_low_soc_demo(self) -> None:
        """Drop SOC to 23% to showcase autonomous low-SOC return-to-dock & CC-CV fast charging."""
        self.battery.soc = 0.23
        self.bms_ekf.x[0] = 0.23 + 0.05
        self.bms_ekf.soc_coulomb = 0.23 + 0.07
        self.send_to_dock()

    def set_fault(self, fault_type: str, severity: float) -> None:
        try:
            ft = FaultType(fault_type)
        except ValueError:
            ft = FaultType.NONE
        self.fault = FaultState(ft, max(0.0, min(1.0, float(severity))))

    def step(self) -> dict:
        dt = self.cfg.dt

        # Advance moving warehouse obstacles every step
        if self.dynamic_enabled:
            for obs in self.dynamic_obstacles:
                obs.step(dt)

        # --- CC-CV Fast Charging Phase ---
        if self.mission_state == "CC_CV_CHARGE":
            chg = self.dock.step_charge(self.battery, dt, self.fault)
            self.last_charge = chg
            self.sim_time_s += dt
            self.step_count += 1
            self.production.tick(dt, is_running=True, is_stopped_fault=False, is_charging=True)
            # Update BMS EKF during charging (-I convention)
            bms_out = self.bms_ekf.step(-chg.charge_current_a, chg.pack_voltage_v, self.battery.soc, dt)
            self.motor.temp_c = max(self.cfg.ambient_temp_c, self.motor.temp_c - 0.12 * dt)

            if chg.phase == "COMPLETE":
                self.mission_state = "NAVIGATE"
                self.arena.goal = self.saved_goal
                self.replan()

            snap = self._build_snapshot(
                torque_nm=0.0,
                id_a=0.0,
                iq_a=0.0,
                i_rms_a=0.0,
                vd_v=0.0,
                vq_v=0.0,
                motor_rpm=0.0,
                elec_power_w=-chg.charge_power_kw * 1000.0,
                mech_power_w=0.0,
                copper_loss_w=0.0,
                iron_loss_w=0.0,
                inverter_loss_w=0.0,
                eff_pct=94.0,
                rs_eff=self.motor.effective_rs(self.fault),
                pack_v=chg.pack_voltage_v,
                batt_i=-chg.charge_current_a,
                r0_eff=self.battery.effective_r0(self.fault),
                tracking_err=0.0,
                f_req=0.0,
                f_grade=0.0,
                regen_clamped=False,
                avoiding_dynamic=False,
                ekf_bms={
                    "soc_ekf_pct": round(bms_out.soc_ekf_pct, 2),
                    "soc_coulomb_pct": round(bms_out.soc_coulomb_pct, 2),
                    "soc_true_pct": round(bms_out.soc_true_pct, 2),
                    "r0_ekf_mohm": round(bms_out.r0_ekf_mohm, 1),
                    "soc_err_ekf_pct": round(bms_out.soc_err_ekf_pct, 2),
                    "soc_err_coulomb_pct": round(bms_out.soc_err_coulomb_pct, 2),
                    "v_innov_v": round(bms_out.v_innov_v, 3),
                },
                ekf_loc={
                    "x_ekf": round(self.loc_ekf.x[0], 2),
                    "y_ekf": round(self.loc_ekf.x[1], 2),
                    "x_odom": round(self.loc_ekf.odom[0], 2),
                    "y_odom": round(self.loc_ekf.odom[1], 2),
                    "err_ekf_m": round(math.hypot(self.loc_ekf.x[0] - self.state.x, self.loc_ekf.x[1] - self.state.y), 3),
                    "err_odom_m": round(math.hypot(self.loc_ekf.odom[0] - self.state.x, self.loc_ekf.odom[1] - self.state.y), 3),
                    "sigma_pos_m": round(math.sqrt(max(0.0, float(self.loc_ekf.P[0, 0] + self.loc_ekf.P[1, 1]))), 3),
                },
            )
            self.last_telemetry = snap
            return snap

        if self.arrived and self.mission_state != "CC_CV_CHARGE":
            return self.last_telemetry

        # Handle latched E-Stop / Thermal Trip (STO safe stop)
        if self.safety.trip_active:
            self.state.v = max(0.0, self.state.v - 2.2 * dt)
            self.mission_state = "ESTOP"
            self.sim_time_s += dt
            self.production.tick(dt, is_running=False, is_stopped_fault=True, is_charging=False)
            self.last_telemetry["t"] = round(self.sim_time_s, 2)
            self.last_telemetry["mission_state"] = "ESTOP"
            self.last_telemetry["pose"]["v"] = round(self.state.v, 3)
            self.last_telemetry["safety"] = self.safety.to_dict()
            net_wh = max(0.0, self.battery.energy_discharged_wh - self.battery.energy_regen_wh)
            self.last_telemetry["production"] = self.production.snapshot(net_wh, self.sim_time_s)
            return self.last_telemetry

        # Auto-dock if SOC falls below 25%
        if (
            self.auto_dock_enabled
            and self.battery.soc < 0.25
            and self.mission_state not in ("RETURN_TO_DOCK", "CC_CV_CHARGE")
        ):
            self.send_to_dock()

        # 1. LiDAR perception
        self.lidar_ranges, self.lidar_points = self.arena.scan_lidar(
            self.state.x, self.state.y, self.state.yaw, self.cfg.lidar_num_rays, self.cfg.lidar_max_range_m
        )

        # 2. Local control (PID vs Eco-MPC vs RL PPO) + DWA dynamic avoidance
        dyn_list = self.dynamic_obstacles if self.dynamic_enabled else []
        cmd = self.controller.compute(
            self.state,
            self.path,
            self.arena,
            self.lidar_ranges,
            dt,
            dynamic_obstacles=dyn_list,
            soc=self.battery.soc,
            motor_temp_c=self.motor.temp_c,
        )

        if self.mission_state != "RETURN_TO_DOCK":
            self.mission_state = "AVOID" if cmd.avoiding_dynamic else "NAVIGATE"

        # 3. Safety Supervisor evaluation (ISO 3691-4 zone + thermal torque derating)
        in_qa_zone = False
        if self.production.stations:
            qa = next((s for s in self.production.stations if s.kind == "qa"), None)
            if qa is not None and math.hypot(self.state.x - qa.x, self.state.y - qa.y) < 3.2:
                in_qa_zone = True

        self.safety.evaluate(
            sim_time_s=self.sim_time_s,
            motor_temp_c=self.motor.temp_c,
            batt_temp_c=self.battery.temp_c,
            soc_pct=self.battery.soc * 100.0,
            fault_type=self.fault.fault_type.value,
            fault_severity=self.fault.severity,
            avoiding_dynamic=cmd.avoiding_dynamic,
            in_qa_zone=in_qa_zone,
        )

        # 4. Mechanical traction demand at current slope (respecting thermal derating)
        grade_deg = self.arena.grade_at(self.state.x, self.state.y, self.state.yaw)
        demand = compute_traction_demand(self.state.v, cmd.accel_cmd_mps2, grade_deg, self.cfg, self.fault)
        derated_torque_cmd = demand.motor_torque_cmd_nm * self.safety.derating_factor

        # 5. Electrical PMSM FOC drive step
        v_bus_est = self.battery.estimate_ocv() - self.battery.v_rc
        motor_out = self.motor.step(derated_torque_cmd, demand.motor_omega_rps, v_bus_est, dt, self.fault)

        # 5. Battery 1-RC ECM step
        batt_out = self.battery.step(motor_out.elec_power_w, dt, self.fault)

        # 6. Vehicle dynamics integration
        integrate_vehicle_state(
            self.state, motor_out.torque_nm, cmd.yaw_rate_cmd_rps, grade_deg, dt, self.cfg, self.fault
        )
        self.state.x = max(0.8, min(self.arena.width_m - 0.8, self.state.x))
        self.state.y = max(0.8, min(self.arena.height_m - 0.8, self.state.y))

        self.sim_time_s += dt
        self.step_count += 1

        # Sensor readings (with optional drift/noise fault)
        noise_scale = self.fault.sensor_noise_scale()
        meas_current = batt_out.current_a + self.fault.sensor_current_bias_a() + float(
            self.rng.normal(0.0, 0.25 * noise_scale)
        )
        meas_speed = max(
            0.0,
            self.state.v + self.fault.sensor_speed_bias_mps() + float(self.rng.normal(0.0, 0.015 * noise_scale)),
        )
        meas_voltage = batt_out.pack_voltage_v + float(self.rng.normal(0.0, 0.06 * noise_scale))

        # 7. Dual EKF updates (BMS SOC/R0 + Localization Sensor Fusion)
        bms_ekf_out = self.bms_ekf.step(meas_current, meas_voltage, self.battery.soc, dt)
        loc_ekf_out = self.loc_ekf.step(
            self.state.x, self.state.y, self.state.yaw, self.state.v, self.state.yaw_rate, dt
        )

        # Arrival / Dock / Continuous Production Workcell Cycle
        goal_dist = math.hypot(self.arena.goal[0] - self.state.x, self.arena.goal[1] - self.state.y)
        if goal_dist < 0.7 and self.state.v < 0.45:
            if self.mission_state == "RETURN_TO_DOCK":
                self.state.v = 0.0
                self.mission_state = "CC_CV_CHARGE"
                self.dock.phase = "CC"
            elif self.production_loop and self.production.stations:
                net_wh = max(0.0, self.battery.energy_discharged_wh - self.battery.energy_regen_wh)
                rms_err = math.sqrt(self.tracking_err_sq_sum / max(1, self.step_count))
                self.production.record_cycle(
                    sim_time_s=self.sim_time_s,
                    net_energy_wh=net_wh,
                    peak_motor_temp_c=self.peak_motor_temp_c,
                    fault_active=self.fault.fault_type != FaultType.NONE,
                    tracking_err_rms_m=rms_err,
                )
                # Alternate continuously between dispatch goal and start station
                sx, sy, _ = self.arena.start
                if math.hypot(self.arena.goal[0] - sx, self.arena.goal[1] - sy) > 4.0:
                    self.arena.goal = (sx, sy)
                else:
                    ship = self.production.stations[-1]
                    self.arena.goal = (ship.x, ship.y)
                self.saved_goal = self.arena.goal
                self.replan()
            else:
                self.arrived = True
                self.mission_state = "ARRIVED"
                self.state.v = 0.0

        self.production.tick(dt, is_running=self.running, is_stopped_fault=self.safety.trip_active, is_charging=False)

        # Accumulate KPIs
        self.peak_motor_temp_c = max(self.peak_motor_temp_c, motor_out.temp_c)
        self.peak_batt_temp_c = max(self.peak_batt_temp_c, batt_out.temp_c)
        self.peak_power_kw = max(self.peak_power_kw, abs(batt_out.power_kw))
        self.tracking_err_sq_sum += cmd.tracking_error_m ** 2
        if abs(motor_out.mech_power_w) > 35.0:
            self.eff_sum += motor_out.efficiency_pct
            self.eff_samples += 1

        if self.step_count % 2 == 0 or self.arrived:
            self.trail.append(
                {
                    "x": round(self.state.x, 2),
                    "y": round(self.state.y, 2),
                    "regen": bool(batt_out.power_kw < -0.02),
                    "v": round(self.state.v, 2),
                }
            )
        if self.step_count % 4 == 0 or self.arrived:
            self.odom_trail.append([round(loc_ekf_out.x_odom, 2), round(loc_ekf_out.y_odom, 2)])
            self.ekf_trail.append([round(loc_ekf_out.x_ekf, 2), round(loc_ekf_out.y_ekf, 2)])

        snap = self._build_snapshot(
            torque_nm=motor_out.torque_nm,
            id_a=motor_out.id_a,
            iq_a=motor_out.iq_a,
            i_rms_a=motor_out.i_rms_a,
            vd_v=motor_out.vd_v,
            vq_v=motor_out.vq_v,
            motor_rpm=motor_out.rpm,
            elec_power_w=motor_out.elec_power_w,
            mech_power_w=motor_out.mech_power_w,
            copper_loss_w=motor_out.copper_loss_w,
            iron_loss_w=motor_out.iron_loss_w,
            inverter_loss_w=motor_out.inverter_loss_w,
            eff_pct=motor_out.efficiency_pct,
            rs_eff=motor_out.rs_eff_ohm,
            pack_v=batt_out.pack_voltage_v,
            batt_i=batt_out.current_a,
            r0_eff=batt_out.r0_eff_ohm,
            tracking_err=cmd.tracking_error_m,
            f_req=demand.required_force_n,
            f_grade=demand.grade_force_n,
            regen_clamped=batt_out.regen_clamped,
            avoiding_dynamic=cmd.avoiding_dynamic,
            meas_current_a=meas_current,
            meas_speed_mps=meas_speed,
            meas_voltage_v=meas_voltage,
            ekf_bms={
                "soc_ekf_pct": round(bms_ekf_out.soc_ekf_pct, 2),
                "soc_coulomb_pct": round(bms_ekf_out.soc_coulomb_pct, 2),
                "soc_true_pct": round(bms_ekf_out.soc_true_pct, 2),
                "r0_ekf_mohm": round(bms_ekf_out.r0_ekf_mohm, 1),
                "soc_err_ekf_pct": round(bms_ekf_out.soc_err_ekf_pct, 2),
                "soc_err_coulomb_pct": round(bms_ekf_out.soc_err_coulomb_pct, 2),
                "v_innov_v": round(bms_ekf_out.v_innov_v, 3),
            },
            ekf_loc={
                "x_ekf": round(loc_ekf_out.x_ekf, 2),
                "y_ekf": round(loc_ekf_out.y_ekf, 2),
                "x_odom": round(loc_ekf_out.x_odom, 2),
                "y_odom": round(loc_ekf_out.y_odom, 2),
                "err_ekf_m": round(loc_ekf_out.err_ekf_m, 3),
                "err_odom_m": round(loc_ekf_out.err_odom_m, 3),
                "sigma_pos_m": round(loc_ekf_out.sigma_pos_m, 3),
            },
        )
        self.last_telemetry = snap
        self.feature_buffer.append(snap["raw_features"])
        if self.step_count % 2 == 0:
            self.telemetry_log.append(
                {
                    "t": snap["t"],
                    "mission_state": snap["mission_state"],
                    "controller": snap["controller"],
                    "x": snap["pose"]["x"],
                    "y": snap["pose"]["y"],
                    "v_mps": snap["pose"]["v"],
                    "grade_pct": snap["pose"]["grade_pct"],
                    "torque_nm": snap["motor"]["torque_nm"],
                    "rpm": snap["motor"]["rpm"],
                    "id_a": snap["motor"]["id_a"],
                    "iq_a": snap["motor"]["iq_a"],
                    "pack_v": snap["battery"]["pack_voltage_v"],
                    "current_a": snap["battery"]["current_a"],
                    "power_kw": snap["battery"]["power_kw"],
                    "soc_true_pct": snap["battery"]["soc_pct"],
                    "soc_ekf_pct": snap["ekf"]["soc_ekf_pct"],
                    "err_ekf_m": snap["ekf"]["err_ekf_m"],
                    "err_odom_m": snap["ekf"]["err_odom_m"],
                    "motor_temp_c": snap["motor"]["temp_c"],
                    "batt_temp_c": snap["battery"]["temp_c"],
                    "wh_per_km": snap["kpis"]["wh_per_km"],
                    "oee_pct": snap["production"]["oee_pct"],
                    "derating_pct": snap["safety"]["derating_pct"],
                }
            )
        return snap

    def _build_snapshot(
        self,
        torque_nm: float,
        id_a: float,
        iq_a: float,
        i_rms_a: float,
        vd_v: float,
        vq_v: float,
        motor_rpm: float,
        elec_power_w: float,
        mech_power_w: float,
        copper_loss_w: float,
        iron_loss_w: float,
        inverter_loss_w: float,
        eff_pct: float,
        rs_eff: float,
        pack_v: float,
        batt_i: float,
        r0_eff: float,
        tracking_err: float,
        f_req: float,
        f_grade: float,
        regen_clamped: bool,
        avoiding_dynamic: bool,
        ekf_bms: dict,
        ekf_loc: dict,
        meas_current_a: Optional[float] = None,
        meas_speed_mps: Optional[float] = None,
        meas_voltage_v: Optional[float] = None,
    ) -> dict:
        net_wh = max(0.0, self.battery.energy_discharged_wh - self.battery.energy_regen_wh)
        dist_km = max(0.001, self.state.distance_m / 1000.0)
        wh_per_km = net_wh / dist_km if self.state.distance_m > 0.5 else 0.0
        rms_err = math.sqrt(self.tracking_err_sq_sum / max(1, self.step_count))
        avg_eff = self.eff_sum / max(1, self.eff_samples)
        ocv = self.battery.estimate_ocv()

        theta = math.radians(self.state.grade_deg)
        f_nom = (
            self.cfg.nominal_mass_kg * self.state.a
            + self.cfg.nominal_mass_kg * self.cfg.gravity * math.sin(theta)
            + self.cfg.rolling_resistance_coeff * self.cfg.nominal_mass_kg * self.cfg.gravity * math.cos(theta)
            + 0.5 * self.cfg.air_density * self.cfg.drag_coeff_area * self.state.v * self.state.v
        )
        m_cur = batt_i if meas_current_a is None else meas_current_a
        m_spd = self.state.v if meas_speed_mps is None else meas_speed_mps
        m_vol = pack_v if meas_voltage_v is None else meas_voltage_v

        raw_features = {
            "t": self.sim_time_s,
            "v_true": self.state.v,
            "v_meas": m_spd,
            "a": self.state.a,
            "grade_deg": self.state.grade_deg,
            "torque_nm": torque_nm,
            "i_rms_a": i_rms_a,
            "copper_loss_w": copper_loss_w,
            "motor_temp_c": self.motor.temp_c,
            "batt_temp_c": self.battery.temp_c,
            "pack_v": m_vol,
            "ocv_v": ocv,
            "batt_i": m_cur,
            "r0_eff": r0_eff,
            "rs_eff": rs_eff,
            "f_actual_n": f_req,
            "f_nom_n": f_nom,
            "elec_power_w": elec_power_w,
            "mech_power_w": mech_power_w,
            "soc": self.battery.soc,
            "soh": self.fault.battery_soh(),
        }

        return {
            "t": round(self.sim_time_s, 2),
            "running": self.running,
            "arrived": self.arrived,
            "mission_state": self.mission_state,
            "avoiding_dynamic": avoiding_dynamic,
            "dynamic_enabled": self.dynamic_enabled,
            "controller": self.controller.mode,
            "ppo_policy_source": self.controller.ppo_policy_source,
            "preset": self.arena.preset_name,
            "speed_multiplier": self.speed_multiplier,
            "pose": {
                "x": round(self.state.x, 3),
                "y": round(self.state.y, 3),
                "yaw": round(self.state.yaw, 4),
                "v": round(self.state.v, 3),
                "a": round(self.state.a, 3),
                "grade_deg": round(self.state.grade_deg, 2),
                "grade_pct": round(math.tan(math.radians(self.state.grade_deg)) * 100.0, 1),
            },
            "motor": {
                "torque_nm": round(torque_nm, 2),
                "rpm": round(motor_rpm, 1),
                "id_a": round(id_a, 2),
                "iq_a": round(iq_a, 2),
                "i_rms_a": round(i_rms_a, 2),
                "vd_v": round(vd_v, 2),
                "vq_v": round(vq_v, 2),
                "mech_power_kw": round(mech_power_w / 1000.0, 3),
                "elec_power_kw": round(elec_power_w / 1000.0, 3),
                "copper_loss_w": round(copper_loss_w, 1),
                "iron_loss_w": round(iron_loss_w, 1),
                "inverter_loss_w": round(inverter_loss_w, 1),
                "efficiency_pct": round(eff_pct, 1),
                "temp_c": round(self.motor.temp_c, 2),
                "rs_eff_ohm": round(rs_eff, 4),
            },
            "battery": {
                "pack_voltage_v": round(m_vol, 2),
                "ocv_v": round(ocv, 2),
                "current_a": round(m_cur, 2),
                "power_kw": round((m_vol * m_cur) / 1000.0, 3),
                "soc_pct": round(self.battery.soc * 100.0, 2),
                "soh_pct": round(self.fault.battery_soh() * 100.0, 1),
                "temp_c": round(self.battery.temp_c, 2),
                "r0_eff_mohm": round(r0_eff * 1000.0, 1),
                "regen_clamped": regen_clamped,
            },
            "ekf": {
                **ekf_bms,
                **ekf_loc,
            },
            "dock": {
                **self.dock.to_dict(),
                "charge_current_a": self.last_charge.charge_current_a if self.last_charge and self.mission_state == "CC_CV_CHARGE" else 0.0,
                "charge_power_kw": self.last_charge.charge_power_kw if self.last_charge and self.mission_state == "CC_CV_CHARGE" else 0.0,
            },
            "production": self.production.snapshot(net_wh, self.sim_time_s),
            "safety": self.safety.to_dict(),
            "dynamic_obstacles": [o.to_dict() for o in self.dynamic_obstacles] if self.dynamic_enabled else [],
            "forces": {
                "traction_n": round(f_req, 1),
                "grade_n": round(f_grade, 1),
                "nominal_n": round(f_nom, 1),
            },
            "kpis": {
                "distance_m": round(self.state.distance_m, 2),
                "trip_time_s": round(self.sim_time_s, 1),
                "energy_discharged_wh": round(self.battery.energy_discharged_wh, 2),
                "energy_regen_wh": round(self.battery.energy_regen_wh, 2),
                "energy_net_wh": round(net_wh, 2),
                "wh_per_km": round(wh_per_km, 1),
                "peak_motor_temp_c": round(self.peak_motor_temp_c, 1),
                "peak_batt_temp_c": round(self.peak_batt_temp_c, 1),
                "peak_power_kw": round(self.peak_power_kw, 2),
                "avg_efficiency_pct": round(avg_eff, 1),
                "tracking_error_rms_m": round(rms_err, 3),
            },
            "fault": self.fault.to_dict(),
            "path": [[round(px, 2), round(py, 2)] for px, py in self.path],
            "trail": list(self.trail),
            "odom_trail": list(self.odom_trail),
            "ekf_trail": list(self.ekf_trail),
            "lidar_points": self.lidar_points,
            "raw_features": raw_features,
        }

    def run_controller_benchmark(self, max_time_s: float = 95.0) -> dict:
        """Run headless 3-way PID vs Eco-MPC vs RL (PPO) comparison on exact current map & fault."""
        results = {}
        curves = {}
        for mode in ("pid", "eco_mpc", "ppo_rl"):
            clone = DigitalTwinEngine(config=self.cfg, preset=self.arena.preset_name)
            clone.arena.obstacles = [type(o)(**o.__dict__) for o in self.arena.obstacles]
            clone.arena.ramps = [type(r)(**r.__dict__) for r in self.arena.ramps]
            clone.arena.start = self.arena.start
            clone.arena.goal = self.arena.goal
            clone.arena.rebuild_grids()
            clone.dynamic_enabled = False  # deterministic apples-to-apples energy benchmark
            clone.auto_dock_enabled = False
            clone.production_loop = False
            clone.set_fault(self.fault.fault_type.value, self.fault.severity)
            clone.reset(controller_mode=mode, keep_fault=True, keep_edits=True)

            series = []
            max_steps = int(max_time_s / self.cfg.dt)
            for i in range(max_steps):
                snap = clone.step()
                if i % 8 == 0 or clone.arrived:
                    series.append(
                        {
                            "t": snap["t"],
                            "speed": snap["pose"]["v"],
                            "power_kw": snap["battery"]["power_kw"],
                            "soc_pct": snap["battery"]["soc_pct"],
                            "motor_temp_c": snap["motor"]["temp_c"],
                        }
                    )
                if clone.arrived:
                    break

            results[mode] = {
                **clone.last_telemetry["kpis"],
                "arrived": clone.arrived,
                "final_soc_pct": clone.last_telemetry["battery"]["soc_pct"],
                "policy_source": clone.controller.ppo_policy_source if mode == "ppo_rl" else mode,
            }
            curves[mode] = series

        pid_wh = max(0.01, results["pid"]["wh_per_km"])
        mpc_sav = 100.0 * (pid_wh - results["eco_mpc"]["wh_per_km"]) / pid_wh
        rl_sav = 100.0 * (pid_wh - results["ppo_rl"]["wh_per_km"]) / pid_wh

        return {
            "preset": self.arena.preset_name,
            "fault": self.fault.to_dict(),
            "pid": results["pid"],
            "eco_mpc": results["eco_mpc"],
            "ppo_rl": results["ppo_rl"],
            "energy_savings_pct": round(mpc_sav, 1),
            "rl_energy_savings_pct": round(rl_sav, 1),
            "regen_diff_wh": round(results["eco_mpc"]["energy_regen_wh"] - results["pid"]["energy_regen_wh"], 2),
            "temp_diff_c": round(results["pid"]["peak_motor_temp_c"] - results["eco_mpc"]["peak_motor_temp_c"], 2),
            "curves": curves,
        }
