import React, { useCallback, useEffect, useRef, useState } from 'react'
import {
  Activity,
  BarChart3,
  Box,
  Cpu,
  Eraser,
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
import { TelemetryCharts } from './components/TelemetryCharts'
import type {
  ArenaMapData,
  BenchmarkResult,
  ControllerMode,
  EditTool,
  FaultOption,
  HistoryPoint,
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

  const [selectedFault, setSelectedFault] = useState('none')
  const [faultSeverity, setFaultSeverity] = useState(0.75)

  const [benchResult, setBenchResult] = useState<BenchmarkResult | null>(null)
  const [benchLoading, setBenchLoading] = useState(false)
  const [trainLoading, setTrainLoading] = useState(false)
  const [trainMsg, setTrainMsg] = useState<string | null>(null)

  const wsRef = useRef<WebSocket | null>(null)
  const lastHistTimeRef = useRef<number>(-1)

  const pushTelemetry = useCallback((t: TelemetryData) => {
    setTelemetry(t)
    if (t.t < lastHistTimeRef.current) {
      // Simulation was reset
      lastHistTimeRef.current = t.t
      setHistory([toHistoryPoint(t)])
      return
    }
    if (t.t - lastHistTimeRef.current >= 0.2) {
      lastHistTimeRef.current = t.t
      setHistory((prev) => {
        const next = [...prev, toHistoryPoint(t)]
        return next.length > 160 ? next.slice(next.length - 160) : next
      })
    }
  }, [])

  // Fetch presets once
  useEffect(() => {
    fetch('/api/presets')
      .then((r) => r.json())
      .then((d) => {
        if (Array.isArray(d.presets)) setPresets(d.presets)
        if (Array.isArray(d.fault_types)) setFaultOptions(d.fault_types)
      })
      .catch(() => {})
  }, [])

  // Connect WebSocket telemetry stream with automatic reconnection
  useEffect(() => {
    let closedByUser = false
    let retryTimer: number | null = null

    const connect = () => {
      const protocol = window.location.protocol === 'https:' ? 'wss' : 'ws'
      const wsUrl = `${protocol}://${window.location.host}/ws/sim`
      const ws = new WebSocket(wsUrl)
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
        if (!closedByUser) {
          retryTimer = window.setTimeout(connect, 1800)
        }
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

  const statusClass = !connected
    ? 'offline'
    : telemetry?.arrived
      ? 'arrived'
      : telemetry?.running
        ? 'running'
        : 'paused'

  const statusLabel = !connected
    ? 'CONNECTING'
    : telemetry?.arrived
      ? 'ARRIVED'
      : telemetry?.running
        ? 'RUNNING'
        : 'PAUSED'

  const health = telemetry?.ai_health

  return (
    <div className="app-shell">
      {/* Top Header Bar */}
      <header className="topbar">
        <div className="brand">
          <div className="brand-icon">
            <Zap size={18} />
          </div>
          <div>
            <h1>AMR / Traction-Drive Digital Twin</h1>
            <div className="brand-sub">Mechanical Dynamics • PMSM FOC • 1-RC Li-ion BMS • A* &amp; Eco-MPC • AI Health</div>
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
          <button className="btn btn-accent" onClick={handleBenchmark} disabled={benchLoading || !connected}>
            <BarChart3 size={13} />
            {benchLoading ? 'Running…' : 'Benchmark'}
          </button>
        </div>
      </header>

      {/* Main Layout */}
      <div className="workspace">
        {/* Left Sidebar: Map Tools, Fault Injector, AI Monitor */}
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
            <p className="hint-text">Click anywhere inside the 2D arena canvas to place obstacles, slopes, or move the A* goal live.</p>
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
                <Cpu size={13} /> AI Health Monitor
              </span>
              {health && <span className={`health-badge ${health.status}`}>{health.status}</span>}
            </div>

            <div style={{ fontSize: 12.5, fontWeight: 600 }}>{health?.label ?? 'Waiting for telemetry…'}</div>
            <div style={{ fontSize: 11, color: 'var(--muted)', marginTop: 2, fontFamily: 'var(--mono)' }}>
              Confidence: {health?.confidence_pct?.toFixed(1) ?? '--'}% • Mode: {health?.model_mode ?? 'init'}
            </div>

            <div style={{ marginTop: 9 }}>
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

            <div className="residual-grid">
              <div className="residual-item">
                <div className="residual-k">Force Residual</div>
                <div className="residual-v">{health?.residuals?.force_res_n?.toFixed(1) ?? '--'} N</div>
              </div>
              <div className="residual-item">
                <div className="residual-k">R₀ Est.</div>
                <div className="residual-v">{health?.residuals?.r0_proxy_mohm?.toFixed(0) ?? '--'} mΩ</div>
              </div>
              <div className="residual-item">
                <div className="residual-k">Rₛ Est.</div>
                <div className="residual-v">{health?.residuals?.rs_proxy_mohm?.toFixed(0) ?? '--'} mΩ</div>
              </div>
              <div className="residual-item">
                <div className="residual-k">I Bias</div>
                <div className="residual-v">{health?.residuals?.current_bias_a?.toFixed(2) ?? '--'} A</div>
              </div>
            </div>

            <button
              className="btn"
              style={{ width: '100%', justifyContent: 'center', marginTop: 10 }}
              onClick={handleTrainML}
              disabled={trainLoading || !connected}
            >
              <Activity size={13} />
              {trainLoading ? 'Training RF Model (~8s)…' : 'Train Random Forest Detector'}
            </button>
            {trainMsg && (
              <div style={{ marginTop: 6, fontSize: 10.5, color: 'var(--emerald)', fontFamily: 'var(--mono)' }}>
                {trainMsg}
              </div>
            )}
          </div>
        </aside>

        {/* Center + Right: KPIs, 2D/3D Viewport, Telemetry Charts */}
        <main className="main-col">
          {/* Live KPI Strip */}
          <div className="kpi-strip">
            <div className="kpi-tile">
              <div className="kpi-label">Battery SOC</div>
              <div className="kpi-value text-emerald">{telemetry ? `${telemetry.battery.soc_pct.toFixed(1)}%` : '--'}</div>
              <div className="kpi-sub">
                {telemetry ? `${telemetry.battery.pack_voltage_v.toFixed(1)} V • SOH ${telemetry.battery.soh_pct.toFixed(0)}%` : '13S Li-ion'}
              </div>
            </div>
            <div className="kpi-tile">
              <div className="kpi-label">Efficiency</div>
              <div className="kpi-value text-cyan">{telemetry ? `${telemetry.kpis.wh_per_km.toFixed(0)} Wh/km` : '--'}</div>
              <div className="kpi-sub">
                {telemetry ? `Avg drive ${telemetry.kpis.avg_efficiency_pct.toFixed(1)}%` : 'Net energy/dist'}
              </div>
            </div>
            <div className="kpi-tile">
              <div className="kpi-label">Regen Recovered</div>
              <div className="kpi-value text-emerald">{telemetry ? `${telemetry.kpis.energy_regen_wh.toFixed(2)} Wh` : '--'}</div>
              <div className="kpi-sub">
                {telemetry ? `Used ${telemetry.kpis.energy_discharged_wh.toFixed(2)} Wh` : 'Braking & hills'}
              </div>
            </div>
            <div className="kpi-tile">
              <div className="kpi-label">Speed / Grade</div>
              <div className="kpi-value text-purple">{telemetry ? `${telemetry.pose.v.toFixed(2)} m/s` : '--'}</div>
              <div className="kpi-sub">
                {telemetry ? `Grade ${telemetry.pose.grade_pct > 0 ? '+' : ''}${telemetry.pose.grade_pct.toFixed(1)}%` : 'Longitudinal'}
              </div>
            </div>
            <div className="kpi-tile">
              <div className="kpi-label">Motor Temp</div>
              <div className={`kpi-value ${(telemetry?.motor.temp_c ?? 25) > 75 ? 'text-rose' : 'text-amber'}`}>
                {telemetry ? `${telemetry.motor.temp_c.toFixed(1)} °C` : '--'}
              </div>
              <div className="kpi-sub">
                {telemetry ? `${telemetry.motor.rpm.toFixed(0)} RPM • ${telemetry.motor.torque_nm.toFixed(2)} Nm` : 'PMSM winding'}
              </div>
            </div>
            <div className="kpi-tile">
              <div className="kpi-label">Distance / Time</div>
              <div className="kpi-value">{telemetry ? `${telemetry.kpis.distance_m.toFixed(1)} m` : '--'}</div>
              <div className="kpi-sub">
                {telemetry ? `t = ${telemetry.t.toFixed(1)} s • RMS ${telemetry.kpis.tracking_error_rms_m.toFixed(2)} m` : 'Mission'}
              </div>
            </div>
          </div>

          {/* 2D / 3D Digital Twin Viewport */}
          <div className="card viewport-card">
            <div className="viewport-bar">
              <div className="legend">
                <span className="legend-item">
                  <span className="swatch" style={{ background: '#22d3ee' }} /> Motoring
                </span>
                <span className="legend-item">
                  <span className="swatch" style={{ background: '#10b981' }} /> Regen
                </span>
                <span className="legend-item">
                  <span className="swatch" style={{ background: '#a78bfa' }} /> A* Path
                </span>
                <span className="legend-item">
                  <span className="swatch" style={{ background: '#d97706' }} /> Uphill
                </span>
                <span className="legend-item">
                  <span className="swatch" style={{ background: '#059669' }} /> Downhill
                </span>
              </div>

              <div style={{ display: 'flex', alignItems: 'center', gap: 8 }}>
                <button className={`btn ${showLidar ? 'btn-accent' : ''}`} style={{ padding: '4px 9px', fontSize: 11 }} onClick={() => setShowLidar((s) => !s)}>
                  LiDAR {showLidar ? 'ON' : 'OFF'}
                </button>
                <div className="segmented" role="group" aria-label="Viewport dimension">
                  <button className={viewMode === '2d' ? 'active' : ''} onClick={() => setViewMode('2d')}>
                    2D Top-Down
                  </button>
                  <button className={viewMode === '3d' ? 'active' : ''} onClick={() => setViewMode('3d')}>
                    3D View
                  </button>
                </div>
              </div>
            </div>

            {mapData && telemetry ? (
              viewMode === '2d' ? (
                <ArenaCanvas2D map={mapData} telemetry={telemetry} tool={tool} showLidar={showLidar} onMapClick={handleMapClick} />
              ) : (
                <ArenaScene3D map={mapData} telemetry={telemetry} showLidar={showLidar} />
              )
            ) : (
              <div className="canvas-frame" style={{ display: 'grid', placeItems: 'center', color: 'var(--muted)' }}>
                Waiting for simulation backend at <code>/ws/sim</code>… Start <code>start.bat</code> or <code>uvicorn main:app</code>.
              </div>
            )}
          </div>

          {/* Live Multi-Domain Telemetry Charts */}
          <TelemetryCharts history={history} />
        </main>
      </div>

      {benchResult && <BenchmarkModal result={benchResult} onClose={() => setBenchResult(null)} />}
    </div>
  )
}
