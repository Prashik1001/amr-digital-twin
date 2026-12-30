export type ControllerMode = 'pid' | 'eco_mpc' | 'ppo_rl'
export type EditTool = 'goal' | 'obstacle' | 'ramp_up' | 'ramp_down' | 'erase'
export type ViewMode = '2d' | '3d'

export interface RectObstacle {
  id: string
  x: number
  y: number
  w: number
  h: number
  height_m: number
  user_added: boolean
}

export interface SlopeRamp {
  id: string
  x: number
  y: number
  w: number
  h: number
  grade_deg: number
  dir_x: number
  dir_y: number
  user_added: boolean
}

export interface DynamicObstacleData {
  id: string
  kind: 'forklift' | 'worker'
  x: number
  y: number
  vx: number
  vy: number
  heading: number
  radius: number
}

export interface DockData {
  x: number
  y: number
  phase: 'IDLE' | 'CC' | 'CV' | 'COMPLETE'
  cc_current_a: number
  cv_voltage_v: number
  target_soc_pct: number
  charge_current_a: number
  charge_power_kw: number
}

export interface EKFData {
  soc_ekf_pct: number
  soc_coulomb_pct: number
  soc_true_pct: number
  r0_ekf_mohm: number
  soc_err_ekf_pct: number
  soc_err_coulomb_pct: number
  v_innov_v: number
  x_ekf: number
  y_ekf: number
  x_odom: number
  y_odom: number
  err_ekf_m: number
  err_odom_m: number
  sigma_pos_m: number
}

export interface ThermalForecast {
  mode: string
  horizon_s: number
  motor_temp_pred_c: number
  batt_temp_pred_c: number
  thermal_rul_min: number
  overheat_risk: 'LOW' | 'MODERATE' | 'HIGH'
}

export interface ArenaMapData {
  preset_name: string
  width_m: number
  height_m: number
  resolution: number
  start: [number, number, number]
  goal: [number, number]
  obstacles: RectObstacle[]
  ramps: SlopeRamp[]
}

export interface PresetOption {
  name: string
  label: string
  description: string
}

export interface FaultOption {
  id: string
  label: string
}

export interface TrailPoint {
  x: number
  y: number
  regen: boolean
  v: number
}

export interface AIHealth {
  status: 'HEALTHY' | 'WARNING' | 'FAULT'
  predicted_fault: string
  label: string
  confidence_pct: number
  anomaly_score: number
  model_mode: string
  residuals: {
    force_res_n?: number
    r0_proxy_mohm?: number
    rs_proxy_mohm?: number
    current_bias_a?: number
    motor_temp_slope_cps?: number
  }
}

export interface TelemetryData {
  t: number
  running: boolean
  arrived: boolean
  mission_state: string
  avoiding_dynamic: boolean
  dynamic_enabled: boolean
  controller: ControllerMode
  ppo_policy_source: string
  preset: string
  speed_multiplier: number
  pose: {
    x: number
    y: number
    yaw: number
    v: number
    a: number
    grade_deg: number
    grade_pct: number
  }
  motor: {
    torque_nm: number
    rpm: number
    id_a: number
    iq_a: number
    i_rms_a: number
    vd_v: number
    vq_v: number
    mech_power_kw: number
    elec_power_kw: number
    copper_loss_w: number
    iron_loss_w: number
    inverter_loss_w: number
    efficiency_pct: number
    temp_c: number
    rs_eff_ohm: number
  }
  battery: {
    pack_voltage_v: number
    ocv_v: number
    current_a: number
    power_kw: number
    soc_pct: number
    soh_pct: number
    temp_c: number
    r0_eff_mohm: number
    regen_clamped: boolean
  }
  ekf: EKFData
  dock: DockData
  dynamic_obstacles: DynamicObstacleData[]
  forces: {
    traction_n: number
    grade_n: number
    nominal_n: number
  }
  kpis: {
    distance_m: number
    trip_time_s: number
    energy_discharged_wh: number
    energy_regen_wh: number
    energy_net_wh: number
    wh_per_km: number
    peak_motor_temp_c: number
    peak_batt_temp_c: number
    peak_power_kw: number
    avg_efficiency_pct: number
    tracking_error_rms_m: number
  }
  fault: {
    fault_type: string
    severity: number
    label: string
  }
  path: [number, number][]
  trail: TrailPoint[]
  odom_trail: [number, number][]
  ekf_trail: [number, number][]
  lidar_points: [number, number][]
  ai_health?: AIHealth
  forecast?: ThermalForecast
  production?: ProductionData
  safety?: SafetyData
}

export interface WorkcellStation {
  id: string
  label: string
  x: number
  y: number
  dwell_s: number
  kind: string
}

export interface ProductionCycle {
  cycle: number
  t_end_s: number
  cycle_time_s: number
  wh_per_unit: number
  peak_temp_c: number
  qa_pass: boolean
  out_of_control: boolean
}

export interface ProductionData {
  availability_pct: number
  performance_pct: number
  quality_pct: number
  oee_pct: number
  takt_time_s: number
  avg_cycle_s: number
  takt_compliant: boolean
  total_cycles: number
  good_units: number
  rework_units: number
  throughput_uph: number
  avg_wh_per_unit: number
  downtime_s: number
  mtbf_min: number
  spc_violations: number
  spc: {
    count: number
    mean: number
    sigma: number
    ucl: number
    lcl: number
  }
  cycles: ProductionCycle[]
  stations: WorkcellStation[]
}

export interface SafetyAlarm {
  id: number
  code: string
  severity: 'INFO' | 'WARNING' | 'CRITICAL'
  message: string
  t_s: number
  acked: boolean
}

export interface SafetyData {
  estop_latched: boolean
  trip_active: boolean
  derating_pct: number
  safety_zone_active: boolean
  safety_speed_limit_mps: number
  unacked_count: number
  alarms: SafetyAlarm[]
}

export interface DoERunRow {
  run_id: number
  controller: string
  payload_kg: number
  gear_ratio: number
  c_roll: number
  r0_mohm: number
  wh_per_km: number
  trip_time_s: number
  regen_wh: number
  peak_motor_temp_c: number
  avg_efficiency_pct: number
  pareto_optimal: boolean
}

export interface DoEResult {
  preset?: string
  num_runs?: number
  runs: DoERunRow[]
  pareto_front: DoERunRow[]
  sensitivities: { factor: string; corr: number; impact_pct: number }[]
  best_design?: DoERunRow
}

export interface HistoryPoint {
  t: number
  torque_nm: number
  rpm: number
  power_kw: number
  id_a: number
  iq_a: number
  pack_voltage_v: number
  soc_pct: number
  soc_ekf_pct: number
  soc_coulomb_pct: number
  err_ekf_m: number
  err_odom_m: number
  r0_ekf_mohm: number
  motor_temp_c: number
  batt_temp_c: number
  grade_pct: number
  traction_n: number
  speed_mps: number
}

export interface BenchmarkSide {
  distance_m: number
  trip_time_s: number
  energy_discharged_wh: number
  energy_regen_wh: number
  energy_net_wh: number
  wh_per_km: number
  peak_motor_temp_c: number
  peak_batt_temp_c: number
  peak_power_kw: number
  avg_efficiency_pct: number
  tracking_error_rms_m: number
  arrived: boolean
  final_soc_pct: number
  policy_source?: string
}

export interface BenchmarkCurvePoint {
  t: number
  speed: number
  power_kw: number
  soc_pct: number
  motor_temp_c: number
}

export interface BenchmarkResult {
  preset: string
  fault: { fault_type: string; severity: number; label: string }
  pid: BenchmarkSide
  eco_mpc: BenchmarkSide
  ppo_rl: BenchmarkSide
  energy_savings_pct: number
  rl_energy_savings_pct: number
  regen_diff_wh: number
  temp_diff_c: number
  curves: {
    pid: BenchmarkCurvePoint[]
    eco_mpc: BenchmarkCurvePoint[]
    ppo_rl: BenchmarkCurvePoint[]
  }
}

export interface MLMetricsResponse {
  model_mode: string
  forecaster_mode: string
  ppo_policy_source: string
  metrics: {
    macro_f1?: number
    accuracy?: number
    num_samples?: number
    classes?: string[]
    confusion_matrix?: number[][]
    per_class?: Record<string, { precision: number; recall: number; f1: number; support: number }>
    feature_importances?: Record<string, number>
  }
}
