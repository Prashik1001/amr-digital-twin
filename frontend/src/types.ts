export type ControllerMode = 'pid' | 'eco_mpc'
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
  controller: ControllerMode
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
  lidar_points: [number, number][]
  ai_health?: AIHealth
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
  energy_savings_pct: number
  regen_diff_wh: number
  temp_diff_c: number
  curves: {
    pid: BenchmarkCurvePoint[]
    eco_mpc: BenchmarkCurvePoint[]
  }
}
