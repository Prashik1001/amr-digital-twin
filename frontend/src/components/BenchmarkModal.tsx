import React from 'react'
import { X } from 'lucide-react'
import {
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
import type { BenchmarkResult } from '../types'

interface Props {
  result: BenchmarkResult
  onClose: () => void
}

export const BenchmarkModal: React.FC<Props> = ({ result, onClose }) => {
  const maxLen = Math.max(
    result.curves.pid.length,
    result.curves.eco_mpc.length,
    result.curves.ppo_rl.length,
  )
  const merged = Array.from({ length: maxLen }, (_, i) => {
    const p = result.curves.pid[i]
    const m = result.curves.eco_mpc[i]
    const r = result.curves.ppo_rl[i]
    return {
      t: p?.t ?? m?.t ?? r?.t ?? i,
      pid_power: p?.power_kw ?? null,
      mpc_power: m?.power_kw ?? null,
      rl_power: r?.power_kw ?? null,
      pid_soc: p?.soc_pct ?? null,
      mpc_soc: m?.soc_pct ?? null,
      rl_soc: r?.soc_pct ?? null,
    }
  })

  const tooltipStyle = {
    backgroundColor: '#0b121c',
    border: '1px solid #344c6c',
    borderRadius: '6px',
    fontSize: '11px',
    color: '#e6edf7',
  }

  return (
    <div className="modal-backdrop" onClick={onClose}>
      <div className="modal-card" onClick={(e) => e.stopPropagation()}>
        <div className="modal-header">
          <div>
            <h2 style={{ fontSize: 16, fontWeight: 700 }}>3-Way Benchmark: PID vs. Eco-MPC vs. RL (PPO)</h2>
            <p style={{ fontSize: 11.5, color: 'var(--muted)', marginTop: 2 }}>
              Arena: <strong>{result.preset}</strong> • Fault: <strong>{result.fault.label}</strong> (
              {Math.round(result.fault.severity * 100)}%) • RL Policy:{' '}
              <code>{result.ppo_rl.policy_source ?? 'distilled_policy'}</code>
            </p>
          </div>
          <button className="btn" onClick={onClose}>
            <X size={14} /> Close
          </button>
        </div>

        <div className="bench-summary">
          <div className="kpi-tile">
            <div className="kpi-label">Eco-MPC Savings</div>
            <div className={`kpi-value ${result.energy_savings_pct >= 0 ? 'text-emerald' : 'text-rose'}`}>
              {result.energy_savings_pct >= 0 ? '+' : ''}
              {result.energy_savings_pct.toFixed(1)}%
            </div>
            <div className="kpi-sub">Wh/km vs PID baseline</div>
          </div>
          <div className="kpi-tile">
            <div className="kpi-label">RL (PPO) Savings</div>
            <div className={`kpi-value ${result.rl_energy_savings_pct >= 0 ? 'text-purple' : 'text-rose'}`}>
              {result.rl_energy_savings_pct >= 0 ? '+' : ''}
              {result.rl_energy_savings_pct.toFixed(1)}%
            </div>
            <div className="kpi-sub">Wh/km vs PID baseline</div>
          </div>
          <div className="kpi-tile">
            <div className="kpi-label">MPC Regen Gain</div>
            <div className="kpi-value text-cyan">
              {result.regen_diff_wh >= 0 ? '+' : ''}
              {result.regen_diff_wh.toFixed(2)} Wh
            </div>
            <div className="kpi-sub">vs PID on descents</div>
          </div>
          <div className="kpi-tile">
            <div className="kpi-label">Motor Temp Delta</div>
            <div className="kpi-value text-amber">
              {result.temp_diff_c >= 0 ? '-' : '+'}
              {Math.abs(result.temp_diff_c).toFixed(1)} °C
            </div>
            <div className="kpi-sub">Eco-MPC thermal margin</div>
          </div>
        </div>

        <div className="charts-grid">
          <div className="chart-box">
            <div className="chart-label">
              <span>DC Bus Power Profile (kW)</span>
            </div>
            <ResponsiveContainer width="100%" height={190}>
              <LineChart data={merged}>
                <CartesianGrid stroke="#1e2d40" strokeDasharray="3 3" />
                <XAxis dataKey="t" stroke="#64748b" fontSize={10} unit="s" />
                <YAxis stroke="#64748b" fontSize={10} />
                <Tooltip contentStyle={tooltipStyle} />
                <Legend wrapperStyle={{ fontSize: 10 }} />
                <ReferenceLine y={0} stroke="#10b981" strokeDasharray="4 3" />
                <Line type="monotone" dataKey="pid_power" name="PID" stroke="#f59e0b" dot={false} strokeWidth={1.8} />
                <Line type="monotone" dataKey="mpc_power" name="Eco-MPC" stroke="#22d3ee" dot={false} strokeWidth={2} />
                <Line type="monotone" dataKey="rl_power" name="RL (PPO)" stroke="#a78bfa" dot={false} strokeWidth={1.8} />
              </LineChart>
            </ResponsiveContainer>
          </div>
          <div className="chart-box">
            <div className="chart-label">
              <span>Battery SOC Trajectory (%)</span>
            </div>
            <ResponsiveContainer width="100%" height={190}>
              <LineChart data={merged}>
                <CartesianGrid stroke="#1e2d40" strokeDasharray="3 3" />
                <XAxis dataKey="t" stroke="#64748b" fontSize={10} unit="s" />
                <YAxis stroke="#64748b" fontSize={10} domain={['auto', 'auto']} />
                <Tooltip contentStyle={tooltipStyle} />
                <Legend wrapperStyle={{ fontSize: 10 }} />
                <Line type="monotone" dataKey="pid_soc" name="PID SOC" stroke="#f59e0b" dot={false} strokeWidth={1.8} />
                <Line type="monotone" dataKey="mpc_soc" name="Eco-MPC SOC" stroke="#10b981" dot={false} strokeWidth={2} />
                <Line type="monotone" dataKey="rl_soc" name="RL (PPO) SOC" stroke="#a78bfa" dot={false} strokeWidth={1.8} />
              </LineChart>
            </ResponsiveContainer>
          </div>
        </div>

        <table className="bench-table">
          <thead>
            <tr>
              <th>Metric</th>
              <th>PID Baseline</th>
              <th>Eco-MPC</th>
              <th>RL (PPO)</th>
            </tr>
          </thead>
          <tbody>
            <tr>
              <td>Specific Energy (Wh/km)</td>
              <td>{result.pid.wh_per_km.toFixed(1)}</td>
              <td className="text-emerald">{result.eco_mpc.wh_per_km.toFixed(1)}</td>
              <td className="text-purple">{result.ppo_rl.wh_per_km.toFixed(1)}</td>
            </tr>
            <tr>
              <td>Net Energy Used (Wh)</td>
              <td>{result.pid.energy_net_wh.toFixed(2)}</td>
              <td>{result.eco_mpc.energy_net_wh.toFixed(2)}</td>
              <td>{result.ppo_rl.energy_net_wh.toFixed(2)}</td>
            </tr>
            <tr>
              <td>Regen Recovered (Wh)</td>
              <td>{result.pid.energy_regen_wh.toFixed(2)}</td>
              <td className="text-cyan">{result.eco_mpc.energy_regen_wh.toFixed(2)}</td>
              <td>{result.ppo_rl.energy_regen_wh.toFixed(2)}</td>
            </tr>
            <tr>
              <td>Trip Time (s)</td>
              <td>{result.pid.trip_time_s.toFixed(1)}</td>
              <td>{result.eco_mpc.trip_time_s.toFixed(1)}</td>
              <td>{result.ppo_rl.trip_time_s.toFixed(1)}</td>
            </tr>
            <tr>
              <td>Peak Motor Temp (°C)</td>
              <td>{result.pid.peak_motor_temp_c.toFixed(1)}</td>
              <td>{result.eco_mpc.peak_motor_temp_c.toFixed(1)}</td>
              <td>{result.ppo_rl.peak_motor_temp_c.toFixed(1)}</td>
            </tr>
            <tr>
              <td>Peak Power (kW)</td>
              <td>{result.pid.peak_power_kw.toFixed(2)}</td>
              <td>{result.eco_mpc.peak_power_kw.toFixed(2)}</td>
              <td>{result.ppo_rl.peak_power_kw.toFixed(2)}</td>
            </tr>
            <tr>
              <td>Average Drive Efficiency (%)</td>
              <td>{result.pid.avg_efficiency_pct.toFixed(1)}</td>
              <td>{result.eco_mpc.avg_efficiency_pct.toFixed(1)}</td>
              <td>{result.ppo_rl.avg_efficiency_pct.toFixed(1)}</td>
            </tr>
            <tr>
              <td>RMS Tracking Error (m)</td>
              <td>{result.pid.tracking_error_rms_m.toFixed(3)}</td>
              <td>{result.eco_mpc.tracking_error_rms_m.toFixed(3)}</td>
              <td>{result.ppo_rl.tracking_error_rms_m.toFixed(3)}</td>
            </tr>
          </tbody>
        </table>
      </div>
    </div>
  )
}
