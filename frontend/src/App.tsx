import { useCallback, useEffect, useRef, useState } from 'react'
import {
  Activity,
  AlertOctagon,
  BarChart3,
  BatteryCharging,
  Box,
  Cpu,
  Download,
  Eraser,
  Factory,
  Flag,
  Play,
  Pause,
  RotateCcw,
  ShieldAlert,
  StepForward,
  Trash2,
  TrendingDown,
  TrendingUp,
  Zap,
} from 'lucide-react'
import { ArenaCanvas2D } from './components/ArenaCanvas2D'
import { ArenaScene3D } from './components/ArenaScene3D'
import { BenchmarkModal } from './components/BenchmarkModal'
import { MLDiagnosticsModal } from './components/MLDiagnosticsModal'
import { PlantRDModal } from './components/PlantRDModal'
import { TelemetryCharts } from './components/TelemetryCharts'
import type {
  ArenaMapData,
  BenchmarkResult,
  ControllerMode,
  DoEResult,
  EditTool,
  FaultOption,
  HistoryPoint,
  MLMetricsResponse,
  PresetOption,
  TelemetryData,
  ViewMode,
} from './types'

const DEFAULT_PRESETS: PresetOption[] = [
  { name: 'warehouse', label: 'Smart Warehouse', description: 'Storage aisles with ramps' },
  { name: 'grade_test', label: 'Traction & Regen Hill', description: 'Alternating steep hills' },
  { name: 'slalom', label: 'Dynamic Slalom', description: 'Obstacle weaving with grade' },
]

const DEFAULT_FAULTS: FaultOption[] = [
  { id: 'none', label: 'Nominal (Healthy)' },
  { id: 'battery_aging', label: 'Battery Aging (High R0)' },
  { id: 'winding_fault', label: 'Stator Winding Fault' },
  { id: 'brake_drag', label: 'Mechanical Brake Drag' },
  { id: 'payload_overload', label: 'Payload Overload' },
  { id: 'sensor_drift', label: 'Current/Speed Sensor Drift' },
]

function toHistoryPoint(t: TelemetryData): HistoryPoint {
  return {
    t: t.t,
    torque_nm: t.motor.torque_nm,
    rpm: t.motor.rpm,
    power_kw: t.battery.power_kw,
    id_a: t.motor.id_a,
    iq_a: t.motor.iq_a,
    pack_voltage_v: t.battery.pack_voltage_v,
    soc_pct: t.battery.soc_pct,
    soc_ekf_pct: t.ekf?.soc_ekf_pct ?? t.battery.soc_pct,
    soc_coulomb_pct: t.ekf?.soc_coulomb_pct ?? t.battery.soc_pct,
    err_ekf_m: t.ekf?.err_ekf_m ?? 0,
    err_odom_m: t.ekf?.err_odom_m ?? 0,
    r0_ekf_mohm: t.ekf?.r0_ekf_mohm ?? 65,
    motor_temp_c: t.motor.temp_c,
    batt_temp_c: t.battery.temp_c,
    grade_pct: t.pose.grade_pct,
    traction_n: t.forces.traction_n,
    speed_mps: t.pose.v,
  }
}

export default function App() {
  const [connected, setConnected] = useState(false)
  const [mapData, setMapData] = useState<ArenaMapData | null>(null)
  const [telemetry, setTelemetry] = useState<TelemetryData | null>(null)
  const [history, setHistory] = useState<HistoryPoint[]>([])
  const [presets, setPresets] = useState<PresetOption[]>(DEFAULT_PRESETS)
  const [faultOptions, setFaultOptions] = useState<FaultOption[]>(DEFAULT_FAULTS)

  const [tool, setTool] = useState<EditTool>('obstacle')
  const [viewMode, setViewMode] = useState<ViewMode>('2d')
  const [showLidar, setShowLidar] = useState(true)
  const [showEKF, setShowEKF] = useState(true)

  const [selectedFault, setSelectedFault] = useState('none')
  const [faultSeverity, setFaultSeverity] = useState(0.75)

  const [benchResult, setBenchResult] = useState<BenchmarkResult | null>(null)
  const [benchLoading, setBenchLoading] = useState(false)
  const [mlModalData, setMlModalData] = useState<MLMetricsResponse | null>(null)
  const [showPlantRD, setShowPlantRD] = useState(false)
  const [doeResult, setDoeResult] = useState<DoEResult | null>(null)
  const [doeLoading, setDoeLoading] = useState(false)
  const [trainLoading, setTrainLoading] = useState(false)
  const [trainMsg, setTrainMsg] = useState<string | null>(null)

  const wsRef = useRef<WebSocket | null>(null)
  const lastHistTimeRef = useRef<number>(-1)

  const pushTelemetry = useCallback((t: TelemetryData) => {
    setTelemetry(t)
    if (t.t < lastHistTimeRef.current) {
      lastHistTimeRef.current = t.t
      setHistory([toHistoryPoint(t)])
      return
    }
    if (t.t - lastHistTimeRef.current >= 0.2) {
      lastHistTimeRef.current = t.t
      setHistory((prev) => {
        const next = [...prev, toHistoryPoint(t)]
        return next.length > 180 ? next.slice(next.length - 180) : next
      })
    }
  }, [])

  useEffect(() => {
    fetch('/api/presets')
      .then((r) => r.json())
      .then((d) => {
        if (Array.isArray(d.presets)) setPresets(d.presets)
        if (Array.isArray(d.fault_types)) setFaultOptions(d.fault_types)
      })
      .catch(() => {})
  }, [])

  useEffect(() => {
    let closedByUser = false
    let retryTimer: number | null = null

    const connect = () => {
      const protocol = window.location.protocol === 'https:' ? 'wss' : 'ws'
      const ws = new WebSocket(`${protocol}://${window.location.host}/ws/sim`)
      wsRef.current = ws

      ws.onopen = () => setConnected(true)
      ws.onmessage = (evt) => {
        try {
          const msg = JSON.parse(evt.data)
          if (msg.map) setMapData(msg.map)
          if (msg.telemetry) pushTelemetry(msg.telemetry)
        } catch {
          // ignore malformed packet
        }
      }
      ws.onclose = () => {
        setConnected(false)
        if (!closedByUser) retryTimer = window.setTimeout(connect, 1800)
      }
      ws.onerror = () => ws.close()
    }

    connect()
    return () => {
      closedByUser = true
      if (retryTimer) window.clearTimeout(retryTimer)
      wsRef.current?.close()
    }
  }, [pushTelemetry])

  const sendControl = async (body: Record<string, unknown>) => {
    const res = await fetch('/api/control', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(body),
    })
    if (res.ok) {
      const data = await res.json()
      if (data.map) setMapData(data.map)
      if (data.telemetry) pushTelemetry(data.telemetry)
    }
  }

  const applyFault = async (faultType: string, severity: number) => {
    setSelectedFault(faultType)
    setFaultSeverity(severity)
    const res = await fetch('/api/fault', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ fault_type: faultType, severity: faultType === 'none' ? 0 : severity }),
    })
    if (res.ok) {
      const data = await res.json()
      if (data.telemetry) pushTelemetry(data.telemetry)
    }
  }

  const handleMapClick = async (wx: number, wy: number) => {
    if (tool === 'goal') {
      await sendControl({ goal_x: wx, goal_y: wy })
    } else if (tool === 'obstacle') {
      const res = await fetch('/api/map/obstacle', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ x: wx, y: wy, w: 2.2, h: 2.2 }),
      })
      if (res.ok) {
        const data = await res.json()
        if (data.map) setMapData(data.map)
      }
    } else if (tool === 'ramp_up' || tool === 'ramp_down') {
      const res = await fetch('/api/map/ramp', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ x: wx, y: wy, grade_deg: tool === 'ramp_up' ? 9.5 : -9.5 }),
      })
      if (res.ok) {
        const data = await res.json()
        if (data.map) setMapData(data.map)
      }
    } else if (tool === 'erase') {
      const res = await fetch('/api/map/erase', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ x: wx, y: wy, radius: 2.2 }),
      })
      if (res.ok) {
        const data = await res.json()
        if (data.map) setMapData(data.map)
      }
    }
  }

  const handleClearEdits = async () => {
    const res = await fetch('/api/map/edits', { method: 'DELETE' })
    if (res.ok) {
      const data = await res.json()
      if (data.map) setMapData(data.map)
      if (data.telemetry) pushTelemetry(data.telemetry)
    }
  }

  const handleBenchmark = async () => {
    setBenchLoading(true)
    try {
      const res = await fetch('/api/benchmark', { method: 'POST' })
      if (res.ok) setBenchResult(await res.json())
    } finally {
      setBenchLoading(false)
    }
  }

  const handleTrainML = async () => {
    setTrainLoading(true)
    setTrainMsg(null)
    try {
      const res = await fetch('/api/ml/train', { method: 'POST' })
      if (res.ok) {
        const data = await res.json()
        setTrainMsg(`RF trained • Macro F1: ${(data.metrics.macro_f1 * 100).toFixed(1)}%`)
      }
    } finally {
      setTrainLoading(false)
    }
  }

  const openMLMetrics = async () => {
    const res = await fetch('/api/ml/metrics')
    if (res.ok) setMlModalData(await res.json())
  }

  const handleRunDoE = async () => {
    setDoeLoading(true)
    try {
      const res = await fetch('/api/rd/doe', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ num_samples: 24 }),
      })
      if (res.ok) setDoeResult(await res.json())
    } finally {
      setDoeLoading(false)
    }
  }

  const handleEstop = async () => {
    const res = await fetch('/api/safety/estop', { method: 'POST' })
    if (res.ok) {
      const data = await res.json()
      if (data.telemetry) pushTelemetry(data.telemetry)
    }
  }

  const handleResetSafety = async () => {
    const res = await fetch('/api/safety/reset', { method: 'POST' })
    if (res.ok) {
      const data = await res.json()
      if (data.telemetry) pushTelemetry(data.telemetry)
    }
  }

  const handleAckAlarm = async (id?: number) => {
    await fetch('/api/safety/ack', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ alarm_id: id ?? null }),
    })
  }

  const statusClass = !connected
    ? 'offline'
    : telemetry?.mission_state === 'CC_CV_CHARGE'
      ? 'arrived'
      : telemetry?.arrived
        ? 'arrived'
        : telemetry?.running
          ? 'running'
          : 'paused'

  const statusLabel = !connected ? 'CONNECTING' : (telemetry?.mission_state ?? (telemetry?.running ? 'RUNNING' : 'PAUSED'))
  const health = telemetry?.ai_health
  const fc = telemetry?.forecast

  return (
    <div className="app-shell">
      <header className="topbar">
        <div className="brand">
          <div className="brand-icon">
            <Zap size={18} />
          </div>
          <div>
            <h1>AMR / Smart-Factory Digital Twin v3</h1>
            <div className="brand-sub">OEE &amp; SPC • R&amp;D DoE &amp; Pareto • ISO 3691-4 Safety • Dual EKF • PID/MPC/RL</div>
          </div>
        </div>

        <div className="topbar-controls">
          <span className={`status-pill ${statusClass}`}>
            <span className="status-dot" />
            {statusLabel}
          </span>

          <select
            className="ctrl-select"
            value={telemetry?.preset ?? 'warehouse'}
            onChange={(e) => sendControl({ preset: e.target.value })}
            aria-label="Arena preset"
          >
            {presets.map((p) => (
              <option key={p.name} value={p.name}>
                {p.label}
              </option>
            ))}
          </select>

          <div className="segmented" role="group" aria-label="Controller mode">
            <button
              className={telemetry?.controller === 'pid' ? 'active' : ''}
              onClick={() => sendControl({ controller: 'pid' as ControllerMode })}
            >
              PID
            </button>
            <button
              className={(telemetry?.controller ?? 'eco_mpc') === 'eco_mpc' ? 'active' : ''}
              onClick={() => sendControl({ controller: 'eco_mpc' as ControllerMode })}
            >
              Eco-MPC
            </button>
            <button
              className={telemetry?.controller === 'ppo_rl' ? 'active' : ''}
              onClick={() => sendControl({ controller: 'ppo_rl' as ControllerMode })}
            >
              RL (PPO)
            </button>
          </div>

          <div className="segmented" role="group" aria-label="Simulation speed">
            {[1, 2, 4].map((mult) => (
              <button
                key={mult}
                className={(telemetry?.speed_multiplier ?? 1) === mult ? 'active' : ''}
                onClick={() => sendControl({ speed_multiplier: mult })}
              >
                {mult}x
              </button>
            ))}
          </div>

          <button
            className="btn btn-primary"
            onClick={() => sendControl({ action: telemetry?.running && !telemetry?.arrived ? 'pause' : 'play' })}
          >
            {telemetry?.running && !telemetry?.arrived ? <Pause size={13} /> : <Play size={13} />}
            {telemetry?.running && !telemetry?.arrived ? 'Pause' : 'Run'}
          </button>
          <button className="btn" onClick={() => sendControl({ action: 'step' })} title="Single 50 ms step">
            <StepForward size={13} />
          </button>
          <button className="btn" onClick={() => sendControl({ action: 'reset' })} title="Reset mission">
            <RotateCcw size={13} />
          </button>
          <button
            className="btn"
            onClick={() => sendControl({ action: 'drain_soc' })}
            title="Drop SOC to 23% to demo autonomous return-to-dock & CC-CV fast charging"
          >
            <BatteryCharging size={13} /> Dock &amp; Charge
          </button>
          <button className="btn btn-accent" onClick={handleBenchmark} disabled={benchLoading || !connected}>
            <BarChart3 size={13} />
            {benchLoading ? 'Running…' : 'Benchmark'}
          </button>
          <button className="btn btn-accent" onClick={() => setShowPlantRD(true)} disabled={!connected}>
            <Factory size={13} /> Plant &amp; R&amp;D
            {(telemetry?.safety?.unacked_count ?? 0) > 0 && (
              <span style={{ color: 'var(--amber)', fontFamily: 'var(--mono)', fontSize: 10 }}>
                ({telemetry?.safety?.unacked_count})
              </span>
            )}
          </button>
          <a className="btn" href="/api/export/telemetry.csv" download="amr_telemetry.csv" style={{ textDecoration: 'none' }} title="Export telemetry CSV">
            <Download size={13} /> CSV
          </a>
          <button
            className={`btn btn-danger ${telemetry?.safety?.estop_latched ? 'latched' : ''}`}
            onClick={telemetry?.safety?.estop_latched ? handleResetSafety : handleEstop}
            title={telemetry?.safety?.estop_latched ? 'Reset Safety Interlocks' : 'Emergency Stop (STO)'}
          >
            <AlertOctagon size={13} />
            {telemetry?.safety?.estop_latched ? 'RESET' : 'E-STOP'}
          </button>
        </div>
      </header>

      <div className="workspace">
        <aside className="sidebar">
          <div className="card">
            <div className="card-title">
              <span className="card-title-left">
                <Box size={13} /> Arena Editor
              </span>
              <button className="btn" style={{ padding: '2px 7px', fontSize: 10 }} onClick={handleClearEdits}>
                <Trash2 size={11} /> Reset Map
              </button>
            </div>
            <div className="tool-grid">
              <button className={`tool-btn ${tool === 'obstacle' ? 'active' : ''}`} onClick={() => setTool('obstacle')}>
                <Box size={13} /> Obstacle
              </button>
              <button className={`tool-btn ${tool === 'goal' ? 'active' : ''}`} onClick={() => setTool('goal')}>
                <Flag size={13} /> Set Goal
              </button>
              <button className={`tool-btn ${tool === 'ramp_up' ? 'active' : ''}`} onClick={() => setTool('ramp_up')}>
                <TrendingUp size={13} /> Uphill +9.5°
              </button>
              <button className={`tool-btn ${tool === 'ramp_down' ? 'active' : ''}`} onClick={() => setTool('ramp_down')}>
                <TrendingDown size={13} /> Downhill -9.5°
              </button>
              <button
                className={`tool-btn ${tool === 'erase' ? 'active' : ''}`}
                style={{ gridColumn: 'span 2' }}
                onClick={() => setTool('erase')}
              >
                <Eraser size={13} /> Erase Obstacle / Ramp
              </button>
            </div>
          </div>

          <div className="card">
            <div className="card-title">
              <span className="card-title-left">
                <ShieldAlert size={13} /> Fault Injection
              </span>
              <span style={{ fontFamily: 'var(--mono)', fontSize: 10, color: selectedFault === 'none' ? 'var(--emerald)' : 'var(--rose)' }}>
                {selectedFault === 'none' ? 'OFF' : `${Math.round(faultSeverity * 100)}%`}
              </span>
            </div>
            <div className="fault-list">
              {faultOptions.map((f) => (
                <button
                  key={f.id}
                  className={`fault-row ${selectedFault === f.id ? 'active' : ''} ${f.id === 'none' ? 'nominal' : ''}`}
                  onClick={() => applyFault(f.id, f.id === 'none' ? 0 : faultSeverity || 0.75)}
                >
                  <span>{f.label}</span>
                  {selectedFault === f.id && <span style={{ fontSize: 10, fontFamily: 'var(--mono)' }}>ACTIVE</span>}
                </button>
              ))}
            </div>
            {selectedFault !== 'none' && (
              <div className="slider-wrap">
                <div className="slider-head">
                  <span>Fault Severity</span>
                  <span>{Math.round(faultSeverity * 100)}%</span>
                </div>
                <input
                  type="range"
                  min={0.15}
                  max={1.0}
                  step={0.05}
                  value={faultSeverity}
                  onChange={(e) => applyFault(selectedFault, parseFloat(e.target.value))}
                />
              </div>
            )}
          </div>

          <div className="card">
            <div className="card-title">
              <span className="card-title-left">
                <Cpu size={13} /> AI Health &amp; Forecast
              </span>
              {health && <span className={`health-badge ${health.status}`}>{health.status}</span>}
            </div>

            <div style={{ fontSize: 12.5, fontWeight: 600 }}>{health?.label ?? 'Waiting for telemetry…'}</div>
            <div style={{ fontSize: 11, color: 'var(--muted)', marginTop: 2, fontFamily: 'var(--mono)' }}>
              Conf: {health?.confidence_pct?.toFixed(1) ?? '--'}% • {health?.model_mode ?? 'init'}
            </div>

            <div style={{ marginTop: 8 }}>
              <div className="slider-head">
                <span>Anomaly Score</span>
                <span>{((health?.anomaly_score ?? 0) * 100).toFixed(0)}%</span>
              </div>
              <div className="meter-track">
                <div
                  className="meter-fill"
                  style={{
                    width: `${Math.min(100, (health?.anomaly_score ?? 0) * 100)}%`,
                    background:
                      (health?.anomaly_score ?? 0) >= 0.65
                        ? 'var(--rose)'
                        : (health?.anomaly_score ?? 0) >= 0.35
                          ? 'var(--amber)'
                          : 'var(--emerald)',
                  }}
                />
              </div>
            </div>

            <div className="forecast-box">
              <div className="forecast-head">
                <span>+30 s Thermal &amp; RUL Forecast</span>
                <span className={fc?.overheat_risk === 'HIGH' ? 'text-rose' : fc?.overheat_risk === 'MODERATE' ? 'text-amber' : 'text-emerald'}>
                  {fc?.overheat_risk ?? 'LOW'}
                </span>
              </div>
              <div style={{ fontFamily: 'var(--mono)', fontSize: 11, display: 'flex', justifyContent: 'space-between' }}>
                <span>Motor: {fc?.motor_temp_pred_c?.toFixed(1) ?? '--'} °C</span>
                <span>RUL: {fc?.thermal_rul_min != null ? (fc.thermal_rul_min >= 99 ? '>99 m' : `${fc.thermal_rul_min.toFixed(1)} m`) : '--'}</span>
              </div>
            </div>

            <div className="residual-grid">
              <div className="residual-item">
                <div className="residual-k">EKF R₀ Est.</div>
                <div className="residual-v">{telemetry?.ekf?.r0_ekf_mohm?.toFixed(0) ?? '--'} mΩ</div>
              </div>
              <div className="residual-item">
                <div className="residual-k">Rₛ Proxy</div>
                <div className="residual-v">{health?.residuals?.rs_proxy_mohm?.toFixed(0) ?? '--'} mΩ</div>
              </div>
              <div className="residual-item">
                <div className="residual-k">Force Res.</div>
                <div className="residual-v">{health?.residuals?.force_res_n?.toFixed(0) ?? '--'} N</div>
              </div>
              <div className="residual-item">
                <div className="residual-k">I Bias</div>
                <div className="residual-v">{health?.residuals?.current_bias_a?.toFixed(2) ?? '--'} A</div>
              </div>
            </div>

            <div style={{ display: 'flex', gap: 6, marginTop: 10 }}>
              <button className="btn" style={{ flex: 1, justifyContent: 'center' }} onClick={handleTrainML} disabled={trainLoading || !connected}>
                <Activity size={12} /> {trainLoading ? 'Training…' : 'Train RF'}
              </button>
              <button className="btn btn-accent" style={{ flex: 1, justifyContent: 'center' }} onClick={openMLMetrics} disabled={!connected}>
                Matrix
              </button>
            </div>
            {trainMsg && (
              <div style={{ marginTop: 6, fontSize: 10.5, color: 'var(--emerald)', fontFamily: 'var(--mono)' }}>
                {trainMsg}
              </div>
            )}
          </div>
        </aside>

        <main className="main-col">
          <div className="kpi-strip">
            <div className="kpi-tile">
              <div className="kpi-label">True / EKF SOC</div>
              <div className="kpi-value text-emerald">
                {telemetry ? `${telemetry.battery.soc_pct.toFixed(1)}%` : '--'}
              </div>
              <div className="kpi-sub">
                {telemetry ? `EKF ${telemetry.ekf.soc_ekf_pct.toFixed(1)}% • Err ${telemetry.ekf.soc_err_ekf_pct.toFixed(1)}%` : 'Dual EKF'}
              </div>
            </div>
            <div className="kpi-tile">
              <div className="kpi-label">EKF vs Odom Error</div>
              <div className="kpi-value text-purple">{telemetry ? `${telemetry.ekf.err_ekf_m.toFixed(2)} m` : '--'}</div>
              <div className="kpi-sub">
                {telemetry ? `Odom drift ${telemetry.ekf.err_odom_m.toFixed(2)} m` : 'Sensor fusion'}
              </div>
            </div>
            <div className="kpi-tile">
              <div className="kpi-label">Efficiency</div>
              <div className="kpi-value text-cyan">{telemetry ? `${telemetry.kpis.wh_per_km.toFixed(0)} Wh/km` : '--'}</div>
              <div className="kpi-sub">
                {telemetry ? `Drive ${telemetry.kpis.avg_efficiency_pct.toFixed(1)}%` : 'Net energy/dist'}
              </div>
            </div>
            <div className="kpi-tile">
              <div className="kpi-label">Regen Recovered</div>
              <div className="kpi-value text-emerald">{telemetry ? `${telemetry.kpis.energy_regen_wh.toFixed(2)} Wh` : '--'}</div>
              <div className="kpi-sub">
                {telemetry ? `Used ${telemetry.kpis.energy_discharged_wh.toFixed(2)} Wh` : 'Hills & braking'}
              </div>
            </div>
            <div className="kpi-tile">
              <div className="kpi-label">Motor Temp</div>
              <div className={`kpi-value ${(telemetry?.motor.temp_c ?? 25) > 75 ? 'text-rose' : 'text-amber'}`}>
                {telemetry ? `${telemetry.motor.temp_c.toFixed(1)} °C` : '--'}
              </div>
              <div className="kpi-sub">
                {telemetry ? `${telemetry.motor.rpm.toFixed(0)} RPM • ${telemetry.pose.grade_pct > 0 ? '+' : ''}${telemetry.pose.grade_pct.toFixed(1)}%` : 'PMSM winding'}
              </div>
            </div>
            <div className="kpi-tile">
              <div className="kpi-label">OEE / Cycles</div>
              <div className="kpi-value text-emerald">
                {telemetry?.production ? `${telemetry.production.oee_pct.toFixed(1)}%` : '--'}
              </div>
              <div className="kpi-sub">
                {telemetry?.production
                  ? `${telemetry.production.total_cycles} cycles • ${telemetry.production.throughput_uph.toFixed(0)} UPH`
                  : 'Smart factory'}
              </div>
            </div>
          </div>

          <div className="card viewport-card">
            <div className="viewport-bar">
              <div className="legend">
                <span className="legend-item">
                  <span className="swatch" style={{ background: '#22d3ee' }} /> Motoring
                </span>
                <span className="legend-item">
                  <span className="swatch" style={{ background: '#10b981' }} /> Regen / Dock
                </span>
                <span className="legend-item">
                  <span className="swatch" style={{ background: '#f59e0b' }} /> Forklift / Odom
                </span>
                <span className="legend-item">
                  <span className="swatch" style={{ background: '#e879f9' }} /> EKF Pose
                </span>
              </div>

              <div style={{ display: 'flex', alignItems: 'center', gap: 6, flexWrap: 'wrap' }}>
                <button
                  className={`btn ${telemetry?.dynamic_enabled ? 'btn-accent' : ''}`}
                  style={{ padding: '4px 8px', fontSize: 10.5 }}
                  onClick={() => sendControl({ dynamic_enabled: !(telemetry?.dynamic_enabled ?? true) })}
                >
                  Traffic {telemetry?.dynamic_enabled ? 'ON' : 'OFF'}
                </button>
                <button
                  className={`btn ${showEKF ? 'btn-accent' : ''}`}
                  style={{ padding: '4px 8px', fontSize: 10.5 }}
                  onClick={() => setShowEKF((s) => !s)}
                >
                  EKF {showEKF ? 'ON' : 'OFF'}
                </button>
                <button
                  className={`btn ${showLidar ? 'btn-accent' : ''}`}
                  style={{ padding: '4px 8px', fontSize: 10.5 }}
                  onClick={() => setShowLidar((s) => !s)}
                >
                  LiDAR {showLidar ? 'ON' : 'OFF'}
                </button>
                <div className="segmented" role="group" aria-label="Viewport dimension">
                  <button className={viewMode === '2d' ? 'active' : ''} onClick={() => setViewMode('2d')}>
                    2D
                  </button>
                  <button className={viewMode === '3d' ? 'active' : ''} onClick={() => setViewMode('3d')}>
                    3D
                  </button>
                </div>
              </div>
            </div>

            {mapData && telemetry ? (
              viewMode === '2d' ? (
                <ArenaCanvas2D
                  map={mapData}
                  telemetry={telemetry}
                  tool={tool}
                  showLidar={showLidar}
                  showEKF={showEKF}
                  onMapClick={handleMapClick}
                />
              ) : (
                <ArenaScene3D map={mapData} telemetry={telemetry} showLidar={showLidar} />
              )
            ) : (
              <div className="canvas-frame" style={{ display: 'grid', placeItems: 'center', color: 'var(--muted)' }}>
                Waiting for simulation backend at <code>/ws/sim</code>…
              </div>
            )}
          </div>

          <TelemetryCharts history={history} />
        </main>
      </div>

      {benchResult && <BenchmarkModal result={benchResult} onClose={() => setBenchResult(null)} />}
      {mlModalData && <MLDiagnosticsModal data={mlModalData} onClose={() => setMlModalData(null)} />}
      {showPlantRD && telemetry?.production && telemetry?.safety && (
        <PlantRDModal
          production={telemetry.production}
          safety={telemetry.safety}
          doeResult={doeResult}
          doeLoading={doeLoading}
          onRunDoE={handleRunDoE}
          onEstop={handleEstop}
          onResetSafety={handleResetSafety}
          onAckAlarm={handleAckAlarm}
          onClose={() => setShowPlantRD(false)}
        />
      )}
    </div>
  )
}
