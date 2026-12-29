import React, { useState } from 'react'
import {
  Area,
  AreaChart,
  CartesianGrid,
  Legend,
  Line,
  LineChart,
  ReferenceLine,
  ResponsiveContainer,
  Tooltip,
  XAxis,
  YAxis,
} from 'recharts'
import type { HistoryPoint } from '../types'

interface Props {
  history: HistoryPoint[]
}

type TabKey = 'powertrain' | 'electrical' | 'ekf' | 'thermal'

export const TelemetryCharts: React.FC<Props> = ({ history }) => {
  const [tab, setTab] = useState<TabKey>('powertrain')

  const tooltipStyle = {
    backgroundColor: '#0b121c',
    border: '1px solid #344c6c',
    borderRadius: '6px',
    fontSize: '11px',
    color: '#e6edf7',
  }

  return (
    <div className="card">
      <div className="card-title" style={{ marginBottom: 10 }}>
        <span className="card-title-left">Live Multi-Domain Telemetry</span>
        <div className="segmented">
          <button className={tab === 'powertrain' ? 'active' : ''} onClick={() => setTab('powertrain')}>
            Powertrain
          </button>
          <button className={tab === 'electrical' ? 'active' : ''} onClick={() => setTab('electrical')}>
            FOC &amp; BMS
          </button>
          <button className={tab === 'ekf' ? 'active' : ''} onClick={() => setTab('ekf')}>
            Dual EKF
          </button>
          <button className={tab === 'thermal' ? 'active' : ''} onClick={() => setTab('thermal')}>
            Thermal &amp; Load
          </button>
        </div>
      </div>

      {tab === 'powertrain' && (
        <div className="charts-grid">
          <div className="chart-box">
            <div className="chart-label">
              <span>DC Bus Power (kW)</span>
              <span className="text-emerald">Below 0 = Regen / Charge</span>
            </div>
            <ResponsiveContainer width="100%" height={175}>
              <AreaChart data={history}>
                <CartesianGrid stroke="#1e2d40" strokeDasharray="3 3" />
                <XAxis dataKey="t" stroke="#64748b" fontSize={10} unit="s" />
                <YAxis stroke="#64748b" fontSize={10} />
                <Tooltip contentStyle={tooltipStyle} />
                <ReferenceLine y={0} stroke="#10b981" strokeDasharray="4 3" />
                <Area type="monotone" dataKey="power_kw" name="Power (kW)" stroke="#22d3ee" fill="rgba(34,211,238,0.18)" isAnimationActive={false} />
              </AreaChart>
            </ResponsiveContainer>
          </div>

          <div className="chart-box">
            <div className="chart-label">
              <span>Motor Torque (Nm) &amp; Speed (m/s)</span>
              <span className="text-purple">PMSM Shaft</span>
            </div>
            <ResponsiveContainer width="100%" height={175}>
              <LineChart data={history}>
                <CartesianGrid stroke="#1e2d40" strokeDasharray="3 3" />
                <XAxis dataKey="t" stroke="#64748b" fontSize={10} unit="s" />
                <YAxis stroke="#64748b" fontSize={10} />
                <Tooltip contentStyle={tooltipStyle} />
                <ReferenceLine y={0} stroke="#334155" />
                <Line type="monotone" dataKey="torque_nm" name="Torque (Nm)" stroke="#a78bfa" dot={false} strokeWidth={2} isAnimationActive={false} />
                <Line type="monotone" dataKey="speed_mps" name="Speed (m/s)" stroke="#34d399" dot={false} strokeWidth={2} isAnimationActive={false} />
              </LineChart>
            </ResponsiveContainer>
          </div>
        </div>
      )}

      {tab === 'electrical' && (
        <div className="charts-grid">
          <div className="chart-box">
            <div className="chart-label">
              <span>FOC dq-Axis Currents (A)</span>
              <span className="text-cyan">MTPA Control</span>
            </div>
            <ResponsiveContainer width="100%" height={175}>
              <LineChart data={history}>
                <CartesianGrid stroke="#1e2d40" strokeDasharray="3 3" />
                <XAxis dataKey="t" stroke="#64748b" fontSize={10} unit="s" />
                <YAxis stroke="#64748b" fontSize={10} />
                <Tooltip contentStyle={tooltipStyle} />
                <ReferenceLine y={0} stroke="#334155" />
                <Line type="monotone" dataKey="iq_a" name="iq (A)" stroke="#22d3ee" dot={false} strokeWidth={2} isAnimationActive={false} />
                <Line type="monotone" dataKey="id_a" name="id (A)" stroke="#f59e0b" dot={false} strokeWidth={2} isAnimationActive={false} />
              </LineChart>
            </ResponsiveContainer>
          </div>

          <div className="chart-box">
            <div className="chart-label">
              <span>Pack Voltage (V) &amp; SOC (%)</span>
              <span className="text-amber">1-RC Thevenin ECM</span>
            </div>
            <ResponsiveContainer width="100%" height={175}>
              <LineChart data={history}>
                <CartesianGrid stroke="#1e2d40" strokeDasharray="3 3" />
                <XAxis dataKey="t" stroke="#64748b" fontSize={10} unit="s" />
                <YAxis yAxisId="v" stroke="#f59e0b" fontSize={10} domain={['auto', 'auto']} />
                <YAxis yAxisId="s" orientation="right" stroke="#10b981" fontSize={10} domain={['auto', 'auto']} />
                <Tooltip contentStyle={tooltipStyle} />
                <Line yAxisId="v" type="monotone" dataKey="pack_voltage_v" name="Voltage (V)" stroke="#f59e0b" dot={false} strokeWidth={2} isAnimationActive={false} />
                <Line yAxisId="s" type="monotone" dataKey="soc_pct" name="SOC (%)" stroke="#10b981" dot={false} strokeWidth={2} isAnimationActive={false} />
              </LineChart>
            </ResponsiveContainer>
          </div>
        </div>
      )}

      {tab === 'ekf' && (
        <div className="charts-grid">
          <div className="chart-box">
            <div className="chart-label">
              <span>BMS EKF SOC Convergence (%)</span>
              <span className="text-emerald">True vs. EKF vs. Coulomb</span>
            </div>
            <ResponsiveContainer width="100%" height={175}>
              <LineChart data={history}>
                <CartesianGrid stroke="#1e2d40" strokeDasharray="3 3" />
                <XAxis dataKey="t" stroke="#64748b" fontSize={10} unit="s" />
                <YAxis stroke="#64748b" fontSize={10} domain={['auto', 'auto']} />
                <Tooltip contentStyle={tooltipStyle} />
                <Legend wrapperStyle={{ fontSize: 10 }} />
                <Line type="monotone" dataKey="soc_pct" name="True SOC" stroke="#10b981" dot={false} strokeWidth={2} isAnimationActive={false} />
                <Line type="monotone" dataKey="soc_ekf_pct" name="EKF Est." stroke="#22d3ee" dot={false} strokeWidth={2} isAnimationActive={false} />
                <Line type="monotone" dataKey="soc_coulomb_pct" name="Coulomb (Biased)" stroke="#f59e0b" strokeDasharray="4 3" dot={false} strokeWidth={1.6} isAnimationActive={false} />
              </LineChart>
            </ResponsiveContainer>
          </div>

          <div className="chart-box">
            <div className="chart-label">
              <span>Localization Error (m) — EKF vs. Odom</span>
              <span className="text-purple">Odometry + IMU + LiDAR</span>
            </div>
            <ResponsiveContainer width="100%" height={175}>
              <LineChart data={history}>
                <CartesianGrid stroke="#1e2d40" strokeDasharray="3 3" />
                <XAxis dataKey="t" stroke="#64748b" fontSize={10} unit="s" />
                <YAxis stroke="#64748b" fontSize={10} />
                <Tooltip contentStyle={tooltipStyle} />
                <Legend wrapperStyle={{ fontSize: 10 }} />
                <Line type="monotone" dataKey="err_odom_m" name="Dead-Reckoning Drift (m)" stroke="#f59e0b" dot={false} strokeWidth={2} isAnimationActive={false} />
                <Line type="monotone" dataKey="err_ekf_m" name="EKF Fused Error (m)" stroke="#e879f9" dot={false} strokeWidth={2} isAnimationActive={false} />
              </LineChart>
            </ResponsiveContainer>
          </div>
        </div>
      )}

      {tab === 'thermal' && (
        <div className="charts-grid">
          <div className="chart-box">
            <div className="chart-label">
              <span>Motor &amp; Battery Temp (°C)</span>
              <span className="text-rose">Lumped Thermal ODE</span>
            </div>
            <ResponsiveContainer width="100%" height={175}>
              <LineChart data={history}>
                <CartesianGrid stroke="#1e2d40" strokeDasharray="3 3" />
                <XAxis dataKey="t" stroke="#64748b" fontSize={10} unit="s" />
                <YAxis stroke="#64748b" fontSize={10} domain={['auto', 'auto']} />
                <Tooltip contentStyle={tooltipStyle} />
                <Line type="monotone" dataKey="motor_temp_c" name="Motor (°C)" stroke="#f43f5e" dot={false} strokeWidth={2} isAnimationActive={false} />
                <Line type="monotone" dataKey="batt_temp_c" name="Battery (°C)" stroke="#f59e0b" dot={false} strokeWidth={2} isAnimationActive={false} />
              </LineChart>
            </ResponsiveContainer>
          </div>

          <div className="chart-box">
            <div className="chart-label">
              <span>Traction Force (N) &amp; Road Grade (%)</span>
              <span className="text-cyan">Longitudinal Dynamics</span>
            </div>
            <ResponsiveContainer width="100%" height={175}>
              <LineChart data={history}>
                <CartesianGrid stroke="#1e2d40" strokeDasharray="3 3" />
                <XAxis dataKey="t" stroke="#64748b" fontSize={10} unit="s" />
                <YAxis yAxisId="f" stroke="#22d3ee" fontSize={10} />
                <YAxis yAxisId="g" orientation="right" stroke="#a78bfa" fontSize={10} />
                <Tooltip contentStyle={tooltipStyle} />
                <ReferenceLine yAxisId="f" y={0} stroke="#334155" />
                <Line yAxisId="f" type="monotone" dataKey="traction_n" name="Force (N)" stroke="#22d3ee" dot={false} strokeWidth={2} isAnimationActive={false} />
                <Line yAxisId="g" type="monotone" dataKey="grade_pct" name="Grade (%)" stroke="#a78bfa" dot={false} strokeWidth={1.8} isAnimationActive={false} />
              </LineChart>
            </ResponsiveContainer>
          </div>
        </div>
      )}
    </div>
  )
}
