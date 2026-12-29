import React from 'react'
import { X } from 'lucide-react'
import { Bar, BarChart, CartesianGrid, ResponsiveContainer, Tooltip, XAxis, YAxis } from 'recharts'
import type { MLMetricsResponse } from '../types'

interface Props {
  data: MLMetricsResponse
  onClose: () => void
}

const SHORT_CLASS: Record<string, string> = {
  none: 'Normal',
  battery_aging: 'Batt Age',
  winding_fault: 'Winding',
  brake_drag: 'Drag',
  payload_overload: 'Overload',
  sensor_drift: 'Sensor',
}

export const MLDiagnosticsModal: React.FC<Props> = ({ data, onClose }) => {
  const m = data.metrics
  const classes = m.classes ?? []
  const cm = m.confusion_matrix ?? []
  const importances = Object.entries(m.feature_importances ?? {})
    .map(([name, val]) => ({ name: name.replace('mean_', '').replace('_ohm', '').replace('_n', ''), val: Number((val * 100).toFixed(1)) }))
    .sort((a, b) => b.val - a.val)
    .slice(0, 8)

  return (
    <div className="modal-backdrop" onClick={onClose}>
      <div className="modal-card" onClick={(e) => e.stopPropagation()}>
        <div className="modal-header">
          <div>
            <h2 style={{ fontSize: 16, fontWeight: 700 }}>AI Model Diagnostics &amp; Confusion Matrix</h2>
            <p style={{ fontSize: 11.5, color: 'var(--muted)', marginTop: 2 }}>
              Fault Detector: <code>{data.model_mode}</code> • Forecaster: <code>{data.forecaster_mode}</code> • RL:{' '}
              <code>{data.ppo_policy_source}</code>
            </p>
          </div>
          <button className="btn" onClick={onClose}>
            <X size={14} /> Close
          </button>
        </div>

        {classes.length === 0 ? (
          <div style={{ padding: 24, textAlign: 'center', color: 'var(--muted)' }}>
            No trained Random Forest metrics found yet. Click <strong>Train Random Forest Detector</strong> in the left sidebar to generate simulation episodes and compute the confusion matrix.
          </div>
        ) : (
          <>
            <div className="bench-summary">
              <div className="kpi-tile">
                <div className="kpi-label">Accuracy</div>
                <div className="kpi-value text-emerald">{((m.accuracy ?? 0) * 100).toFixed(1)}%</div>
                <div className="kpi-sub">Held-out test split</div>
              </div>
              <div className="kpi-tile">
                <div className="kpi-label">Macro F1</div>
                <div className="kpi-value text-cyan">{((m.macro_f1 ?? 0) * 100).toFixed(1)}%</div>
                <div className="kpi-sub">Balanced across 6 classes</div>
              </div>
              <div className="kpi-tile">
                <div className="kpi-label">Training Windows</div>
                <div className="kpi-value text-purple">{m.num_samples ?? 0}</div>
                <div className="kpi-sub">1.5 s physics-residual windows</div>
              </div>
            </div>

            <div className="charts-grid">
              <div className="chart-box" style={{ overflowX: 'auto' }}>
                <div className="chart-label">
                  <span>Confusion Matrix (Rows: True • Cols: Predicted)</span>
                </div>
                <table className="cm-table">
                  <thead>
                    <tr>
                      <th>True \ Pred</th>
                      {classes.map((c) => (
                        <th key={c}>{SHORT_CLASS[c] ?? c}</th>
                      ))}
                    </tr>
                  </thead>
                  <tbody>
                    {cm.map((row, ri) => {
                      const rowSum = row.reduce((a, b) => a + b, 0) || 1
                      return (
                        <tr key={classes[ri]}>
                          <th>{SHORT_CLASS[classes[ri]] ?? classes[ri]}</th>
                          {row.map((val, ci) => {
                            const frac = val / rowSum
                            const bg =
                              ri === ci
                                ? `rgba(16, 185, 129, ${Math.max(0.12, frac * 0.72)})`
                                : val > 0
                                  ? `rgba(244, 63, 94, ${Math.min(0.65, frac * 0.9)})`
                                  : 'transparent'
                            return (
                              <td key={ci} style={{ background: bg }}>
                                {val}
                              </td>
                            )
                          })}
                        </tr>
                      )
                    })}
                  </tbody>
                </table>
              </div>

              <div className="chart-box">
                <div className="chart-label">
                  <span>Top Physics-Residual Feature Importances (%)</span>
                </div>
                <ResponsiveContainer width="100%" height={200}>
                  <BarChart data={importances} layout="vertical" margin={{ left: 26 }}>
                    <CartesianGrid stroke="#1e2d40" strokeDasharray="3 3" />
                    <XAxis type="number" stroke="#64748b" fontSize={10} unit="%" />
                    <YAxis type="category" dataKey="name" stroke="#94a3b8" fontSize={9.5} width={92} />
                    <Tooltip
                      contentStyle={{
                        backgroundColor: '#0b121c',
                        border: '1px solid #344c6c',
                        borderRadius: '6px',
                        fontSize: '11px',
                      }}
                    />
                    <Bar dataKey="val" name="Importance (%)" fill="#22d3ee" radius={[0, 4, 4, 0]} />
                  </BarChart>
                </ResponsiveContainer>
              </div>
            </div>

            {m.per_class && (
              <table className="bench-table">
                <thead>
                  <tr>
                    <th>Fault Class</th>
                    <th>Precision</th>
                    <th>Recall</th>
                    <th>F1-Score</th>
                    <th>Support</th>
                  </tr>
                </thead>
                <tbody>
                  {classes.map((c) => {
                    const row = m.per_class?.[c]
                    return (
                      <tr key={c}>
                        <td>{SHORT_CLASS[c] ?? c}</td>
                        <td>{row ? `${(row.precision * 100).toFixed(1)}%` : '--'}</td>
                        <td>{row ? `${(row.recall * 100).toFixed(1)}%` : '--'}</td>
                        <td className="text-emerald">{row ? `${(row.f1 * 100).toFixed(1)}%` : '--'}</td>
                        <td>{row?.support ?? '--'}</td>
                      </tr>
                    )
                  })}
                </tbody>
              </table>
            )}
          </>
        )}
      </div>
    </div>
  )
}
