import React, { useState } from 'react'
import { AlertOctagon, CheckCircle2, Download, FlaskConical, Play, RotateCcw, Shield, X } from 'lucide-react'
import {
  Bar,
  BarChart,
  CartesianGrid,
  Cell,
  Legend,
  Line,
  LineChart,
  ReferenceLine,
  ResponsiveContainer,
  Scatter,
  ScatterChart,
  Tooltip,
  XAxis,
  YAxis,
  ZAxis,
} from 'recharts'
import type { DoEResult, ProductionData, SafetyData } from '../types'

interface Props {
  production: ProductionData
  safety: SafetyData
  doeResult: DoEResult | null
  doeLoading: boolean
  onRunDoE: () => void
  onEstop: () => void
  onResetSafety: () => void
  onAckAlarm: (id?: number) => void
  onClose: () => void
}

type ModalTab = 'oee' | 'doe' | 'safety'

export const PlantRDModal: React.FC<Props> = ({
  production,
  safety,
  doeResult,
  doeLoading,
  onRunDoE,
  onEstop,
  onResetSafety,
  onAckAlarm,
  onClose,
}) => {
  const [tab, setTab] = useState<ModalTab>('oee')

  const tooltipStyle = {
    backgroundColor: '#0b121c',
    border: '1px solid #344c6c',
    borderRadius: '6px',
    fontSize: '11px',
    color: '#e6edf7',
  }

  return (
    <div className="modal-backdrop" onClick={onClose}>
      <div className="modal-card" style={{ width: 'min(980px, 100%)' }} onClick={(e) => e.stopPropagation()}>
        <div className="modal-header">
          <div>
            <h2 style={{ fontSize: 16, fontWeight: 700 }}>Smart Factory Production, R&amp;D &amp; Safety Suite</h2>
            <p style={{ fontSize: 11.5, color: 'var(--muted)', marginTop: 2 }}>
              OEE &amp; SPC (±3σ) • Monte Carlo DoE &amp; Pareto Optimization • ISO 3691-4 &amp; ISA-18.2 Alarms
            </p>
          </div>
          <div style={{ display: 'flex', gap: 8, alignItems: 'center' }}>
            <div className="segmented">
              <button className={tab === 'oee' ? 'active' : ''} onClick={() => setTab('oee')}>
                OEE &amp; SPC
              </button>
              <button className={tab === 'doe' ? 'active' : ''} onClick={() => setTab('doe')}>
                R&amp;D DoE
              </button>
              <button className={tab === 'safety' ? 'active' : ''} onClick={() => setTab('safety')}>
                Safety ({safety.unacked_count})
              </button>
            </div>
            <button className="btn" onClick={onClose}>
              <X size={14} /> Close
            </button>
          </div>
        </div>

        {/* Tab 1: OEE & SPC */}
        {tab === 'oee' && (
          <>
            <div className="bench-summary">
              <div className="kpi-tile">
                <div className="kpi-label">OEE Score</div>
                <div className="kpi-value text-emerald">{production.oee_pct.toFixed(1)}%</div>
                <div className="kpi-sub">
                  A {production.availability_pct}% × P {production.performance_pct}% × Q {production.quality_pct}%
                </div>
              </div>
              <div className="kpi-tile">
                <div className="kpi-label">Throughput</div>
                <div className="kpi-value text-cyan">{production.throughput_uph.toFixed(1)} UPH</div>
                <div className="kpi-sub">
                  {production.good_units} good • {production.rework_units} rework
                </div>
              </div>
              <div className="kpi-tile">
                <div className="kpi-label">Cycle vs Takt</div>
                <div className={`kpi-value ${production.takt_compliant ? 'text-emerald' : 'text-amber'}`}>
                  {production.avg_cycle_s.toFixed(1)} s
                </div>
                <div className="kpi-sub">Takt target: {production.takt_time_s} s</div>
              </div>
              <div className="kpi-tile">
                <div className="kpi-label">Energy / Unit</div>
                <div className="kpi-value text-purple">{production.avg_wh_per_unit.toFixed(2)} Wh</div>
                <div className="kpi-sub">MTBF: {production.mtbf_min.toFixed(1)} min</div>
              </div>
            </div>

            <div className="chart-box">
              <div className="chart-label">
                <span>SPC X-bar Control Chart — Cycle Time (s) with ±3σ Limits</span>
                <span className={production.spc_violations > 0 ? 'text-rose' : 'text-emerald'}>
                  Violations: {production.spc_violations}
                </span>
              </div>
              {production.cycles.length === 0 ? (
                <div style={{ padding: 28, textAlign: 'center', color: 'var(--muted)', fontSize: 12 }}>
                  Waiting for the AMR to complete its first production cycle (`CNC → Dispatch`)… Use <strong>4x</strong> speed to populate SPC cycles quickly!
                </div>
              ) : (
                <ResponsiveContainer width="100%" height={200}>
                  <LineChart data={production.cycles}>
                    <CartesianGrid stroke="#1e2d40" strokeDasharray="3 3" />
                    <XAxis dataKey="cycle" stroke="#64748b" fontSize={10} />
                    <YAxis stroke="#64748b" fontSize={10} domain={['auto', 'auto']} />
                    <Tooltip contentStyle={tooltipStyle} />
                    <Legend wrapperStyle={{ fontSize: 10 }} />
                    <ReferenceLine y={production.spc.ucl} stroke="#f43f5e" strokeDasharray="4 3" label={{ value: 'UCL +3σ', fill: '#f43f5e', fontSize: 10 }} />
                    <ReferenceLine y={production.spc.mean} stroke="#10b981" strokeDasharray="2 2" label={{ value: 'Mean', fill: '#10b981', fontSize: 10 }} />
                    <ReferenceLine y={production.spc.lcl} stroke="#f59e0b" strokeDasharray="4 3" label={{ value: 'LCL -3σ', fill: '#f59e0b', fontSize: 10 }} />
                    <Line type="monotone" dataKey="cycle_time_s" name="Cycle Time (s)" stroke="#22d3ee" strokeWidth={2} dot={{ r: 4 }} />
                  </LineChart>
                </ResponsiveContainer>
              )}
            </div>

            {production.cycles.length > 0 && (
              <table className="bench-table">
                <thead>
                  <tr>
                    <th>Cycle #</th>
                    <th>Cycle Time (s)</th>
                    <th>Energy / Unit (Wh)</th>
                    <th>Peak Motor (°C)</th>
                    <th>QA Status</th>
                    <th>SPC State</th>
                  </tr>
                </thead>
                <tbody>
                  {production.cycles.slice(-6).reverse().map((c) => (
                    <tr key={c.cycle}>
                      <td>#{c.cycle}</td>
                      <td>{c.cycle_time_s.toFixed(1)}</td>
                      <td>{c.wh_per_unit.toFixed(2)}</td>
                      <td>{c.peak_temp_c.toFixed(1)}</td>
                      <td className={c.qa_pass ? 'text-emerald' : 'text-rose'}>{c.qa_pass ? 'PASS' : 'REWORK'}</td>
                      <td className={c.out_of_control ? 'text-amber' : 'text-cyan'}>{c.out_of_control ? 'OOC (>3σ)' : 'IN CTRL'}</td>
                    </tr>
                  ))}
                </tbody>
              </table>
            )}
          </>
        )}

        {/* Tab 2: R&D DoE & Pareto */}
        {tab === 'doe' && (
          <>
            <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: 12, flexWrap: 'wrap', gap: 8 }}>
              <div style={{ fontSize: 12, color: 'var(--muted)' }}>
                Automated Monte Carlo parameter sweep across <strong>Payload, Gear Ratio, Rolling Resistance &amp; Battery R₀</strong>.
              </div>
              <div style={{ display: 'flex', gap: 8 }}>
                <button className="btn btn-primary" onClick={onRunDoE} disabled={doeLoading}>
                  <FlaskConical size={13} /> {doeLoading ? 'Running 24-Run Sweep…' : 'Run 24-Run DoE Sweep'}
                </button>
                {doeResult && doeResult.runs.length > 0 && (
                  <a className="btn btn-accent" href="/api/export/doe.csv" download="amr_doe_study.csv" style={{ textDecoration: 'none' }}>
                    <Download size={13} /> Export DoE CSV
                  </a>
                )}
              </div>
            </div>

            {!doeResult || doeResult.runs.length === 0 ? (
              <div className="chart-box" style={{ padding: 36, textAlign: 'center', color: 'var(--muted)' }}>
                Click <strong>Run 24-Run DoE Sweep</strong> to compute the Pareto trade-off front and sensitivity tornado chart.
              </div>
            ) : (
              <>
                {doeResult.best_design && (
                  <div className="bench-summary">
                    <div className="kpi-tile">
                      <div className="kpi-label">Best Energy Design</div>
                      <div className="kpi-value text-emerald">{doeResult.best_design.wh_per_km.toFixed(1)} Wh/km</div>
                      <div className="kpi-sub">Run #{doeResult.best_design.run_id} • {doeResult.best_design.controller.toUpperCase()}</div>
                    </div>
                    <div className="kpi-tile">
                      <div className="kpi-label">Optimal Gear Ratio</div>
                      <div className="kpi-value text-cyan">{doeResult.best_design.gear_ratio.toFixed(2)}:1</div>
                      <div className="kpi-sub">Payload {doeResult.best_design.payload_kg} kg</div>
                    </div>
                    <div className="kpi-tile">
                      <div className="kpi-label">Pareto Optimal Pts</div>
                      <div className="kpi-value text-purple">{doeResult.pareto_front.length} / {doeResult.runs.length}</div>
                      <div className="kpi-sub">Min Wh/km vs Time</div>
                    </div>
                  </div>
                )}

                <div className="charts-grid">
                  <div className="chart-box">
                    <div className="chart-label">
                      <span>Pareto Front: Trip Time (s) vs Energy (Wh/km)</span>
                      <span className="text-emerald">Green = Pareto Optimal</span>
                    </div>
                    <ResponsiveContainer width="100%" height={210}>
                      <ScatterChart margin={{ top: 8, right: 12, left: 0, bottom: 8 }}>
                        <CartesianGrid stroke="#1e2d40" strokeDasharray="3 3" />
                        <XAxis type="number" dataKey="trip_time_s" name="Time" unit="s" stroke="#64748b" fontSize={10} />
                        <YAxis type="number" dataKey="wh_per_km" name="Wh/km" stroke="#64748b" fontSize={10} />
                        <ZAxis range={[55, 55]} />
                        <Tooltip cursor={{ strokeDasharray: '3 3' }} contentStyle={tooltipStyle} />
                        <Scatter name="Design Runs" data={doeResult.runs}>
                          {doeResult.runs.map((entry, idx) => (
                            <Cell key={idx} fill={entry.pareto_optimal ? '#10b981' : '#475569'} />
                          ))}
                        </Scatter>
                      </ScatterChart>
                    </ResponsiveContainer>
                  </div>

                  <div className="chart-box">
                    <div className="chart-label">
                      <span>Sensitivity Analysis — Impact on Wh/km (%)</span>
                    </div>
                    <ResponsiveContainer width="100%" height={210}>
                      <BarChart data={doeResult.sensitivities} layout="vertical" margin={{ left: 32 }}>
                        <CartesianGrid stroke="#1e2d40" strokeDasharray="3 3" />
                        <XAxis type="number" stroke="#64748b" fontSize={10} unit="%" domain={[0, 100]} />
                        <YAxis type="category" dataKey="factor" stroke="#94a3b8" fontSize={10} width={108} />
                        <Tooltip contentStyle={tooltipStyle} />
                        <Bar dataKey="impact_pct" name="|Correlation| (%)" fill="#22d3ee" radius={[0, 4, 4, 0]} />
                      </BarChart>
                    </ResponsiveContainer>
                  </div>
                </div>
              </>
            )}
          </>
        )}

        {/* Tab 3: Safety & ISA-18.2 Alarms */}
        {tab === 'safety' && (
          <>
            <div className="bench-summary">
              <div className="kpi-tile">
                <div className="kpi-label">E-Stop Interlock</div>
                <div className={`kpi-value ${safety.estop_latched ? 'text-rose' : 'text-emerald'}`}>
                  {safety.estop_latched ? 'LATCHED' : 'ARMED'}
                </div>
                <div className="kpi-sub">Safe Torque Off (STO)</div>
              </div>
              <div className="kpi-tile">
                <div className="kpi-label">Thermal Derating</div>
                <div className={`kpi-value ${safety.derating_pct < 100 ? 'text-amber' : 'text-cyan'}`}>
                  {safety.derating_pct}%
                </div>
                <div className="kpi-sub">Linear throttle &gt;82 °C</div>
              </div>
              <div className="kpi-tile">
                <div className="kpi-label">ISO 3691-4 Speed Cap</div>
                <div className="kpi-value text-purple">{safety.safety_speed_limit_mps.toFixed(2)} m/s</div>
                <div className="kpi-sub">{safety.safety_zone_active ? 'Restricted zone active' : 'Nominal corridor'}</div>
              </div>
            </div>

            <div style={{ display: 'flex', gap: 8, marginBottom: 12, flexWrap: 'wrap' }}>
              <button className={`btn btn-danger ${safety.estop_latched ? 'latched' : ''}`} onClick={onEstop}>
                <AlertOctagon size={13} /> Trigger E-STOP
              </button>
              <button className="btn btn-primary" onClick={onResetSafety}>
                <RotateCcw size={13} /> Reset Interlocks
              </button>
              <button className="btn" onClick={() => onAckAlarm(undefined)}>
                <CheckCircle2 size={13} /> Acknowledge All Alarms
              </button>
            </div>

            <div className="chart-box" style={{ maxHeight: 280, overflowY: 'auto' }}>
              <div className="chart-label">
                <span><Shield size={11} style={{ verticalAlign: 'middle', marginRight: 4 }} />ISA-18.2 Alarm &amp; Event Log</span>
                <span>{safety.unacked_count} unacknowledged</span>
              </div>
              {safety.alarms.length === 0 ? (
                <div style={{ padding: 20, textAlign: 'center', color: 'var(--muted)' }}>
                  No alarms recorded. Plant operating nominally.
                </div>
              ) : (
                <table className="bench-table" style={{ marginTop: 0 }}>
                  <thead>
                    <tr>
                      <th>Time</th>
                      <th>Code</th>
                      <th>Severity</th>
                      <th>Message</th>
                      <th>Action</th>
                    </tr>
                  </thead>
                  <tbody>
                    {safety.alarms.map((a) => (
                      <tr key={a.id} style={{ opacity: a.acked ? 0.6 : 1 }}>
                        <td>{a.t_s.toFixed(1)} s</td>
                        <td>{a.code}</td>
                        <td><span className={`sev-pill ${a.severity}`}>{a.severity}</span></td>
                        <td style={{ fontFamily: 'var(--font)' }}>{a.message}</td>
                        <td>
                          {!a.acked ? (
                            <button className="btn" style={{ padding: '2px 7px', fontSize: 10 }} onClick={() => onAckAlarm(a.id)}>
                              <Play size={9} /> ACK
                            </button>
                          ) : (
                            <span style={{ color: 'var(--muted)', fontSize: 10 }}>ACKED</span>
                          )}
                        </td>
                      </tr>
                    ))}
                  </tbody>
                </table>
              )}
            </div>
          </>
        )}
      </div>
    </div>
  )
}
