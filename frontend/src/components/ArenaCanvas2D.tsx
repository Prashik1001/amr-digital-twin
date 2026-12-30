import React, { useEffect, useRef, useState } from 'react'
import type { ArenaMapData, EditTool, TelemetryData } from '../types'

interface Props {
  map: ArenaMapData
  telemetry: TelemetryData
  tool: EditTool
  showLidar: boolean
  showEKF: boolean
  onMapClick: (worldX: number, worldY: number) => void
}

export const ArenaCanvas2D: React.FC<Props> = ({ map, telemetry, tool, showLidar, showEKF, onMapClick }) => {
  const canvasRef = useRef<HTMLCanvasElement | null>(null)
  const containerRef = useRef<HTMLDivElement | null>(null)
  const [hoverCoord, setHoverCoord] = useState<[number, number] | null>(null)
  const [canvasSize, setCanvasSize] = useState<{ w: number; h: number }>({ w: 800, h: 480 })

  useEffect(() => {
    const el = containerRef.current
    if (!el) return
    const obs = new ResizeObserver((entries) => {
      const rect = entries[0].contentRect
      if (rect.width > 0 && rect.height > 0) {
        setCanvasSize({ w: rect.width, h: rect.height })
      }
    })
    obs.observe(el)
    return () => obs.disconnect()
  }, [])

  useEffect(() => {
    const canvas = canvasRef.current
    if (!canvas) return
    const ctx = canvas.getContext('2d')
    if (!ctx) return

    const dpr = window.devicePixelRatio || 1
    canvas.width = Math.round(canvasSize.w * dpr)
    canvas.height = Math.round(canvasSize.h * dpr)
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0)

    const pad = 16
    const drawW = canvasSize.w - pad * 2
    const drawH = canvasSize.h - pad * 2
    const scale = Math.min(drawW / map.width_m, drawH / map.height_m)
    const offsetX = pad + (drawW - map.width_m * scale) * 0.5
    const offsetY = pad + (drawH - map.height_m * scale) * 0.5

    const toPx = (wx: number, wy: number): [number, number] => [
      offsetX + wx * scale,
      offsetY + (map.height_m - wy) * scale,
    ]

    ctx.fillStyle = '#060b12'
    ctx.fillRect(0, 0, canvasSize.w, canvasSize.h)
    ctx.fillStyle = '#0c1420'
    ctx.fillRect(offsetX, offsetY, map.width_m * scale, map.height_m * scale)

    // Grid lines
    ctx.lineWidth = 1
    for (let x = 0; x <= map.width_m; x += 2) {
      const [px] = toPx(x, 0)
      ctx.strokeStyle = x % 10 === 0 ? 'rgba(56, 82, 114, 0.45)' : 'rgba(34, 50, 72, 0.25)'
      ctx.beginPath()
      ctx.moveTo(px, offsetY)
      ctx.lineTo(px, offsetY + map.height_m * scale)
      ctx.stroke()
    }
    for (let y = 0; y <= map.height_m; y += 2) {
      const [, py] = toPx(0, y)
      ctx.strokeStyle = y % 10 === 0 ? 'rgba(56, 82, 114, 0.45)' : 'rgba(34, 50, 72, 0.25)'
      ctx.beginPath()
      ctx.moveTo(offsetX, py)
      ctx.lineTo(offsetX + map.width_m * scale, py)
      ctx.stroke()
    }

    // Slope ramps
    for (const r of map.ramps) {
      const [cx, cy] = toPx(r.x, r.y)
      const rw = r.w * scale
      const rh = r.h * scale
      const isUp = r.grade_deg >= 0
      ctx.save()
      ctx.fillStyle = isUp ? 'rgba(245, 158, 11, 0.16)' : 'rgba(16, 185, 129, 0.16)'
      ctx.strokeStyle = isUp ? 'rgba(245, 158, 11, 0.65)' : 'rgba(16, 185, 129, 0.65)'
      ctx.lineWidth = 1.4
      ctx.fillRect(cx - rw / 2, cy - rh / 2, rw, rh)
      ctx.strokeRect(cx - rw / 2, cy - rh / 2, rw, rh)

      const angle = Math.atan2(-r.dir_y, r.dir_x)
      ctx.translate(cx, cy)
      ctx.rotate(angle)
      ctx.strokeStyle = isUp ? 'rgba(251, 191, 36, 0.6)' : 'rgba(52, 211, 153, 0.6)'
      ctx.lineWidth = 1.6
      const spacing = Math.max(12, Math.min(20, rw * 0.25))
      for (let ox = -spacing; ox <= spacing; ox += spacing) {
        ctx.beginPath()
        ctx.moveTo(ox - 5, -7)
        ctx.lineTo(ox + 3, 0)
        ctx.lineTo(ox - 5, 7)
        ctx.stroke()
      }
      ctx.restore()

      ctx.fillStyle = isUp ? '#fcd34d' : '#6ee7b7'
      ctx.font = '600 10px ui-monospace, monospace'
      ctx.textAlign = 'center'
      ctx.fillText(`${r.grade_deg > 0 ? '+' : ''}${r.grade_deg.toFixed(1)}°`, cx, cy - rh / 2 + 12)
    }

    // Factory Workcell Stations (CNC Load -> QA Inspect -> Dispatch)
    if (telemetry.production?.stations) {
      for (const st of telemetry.production.stations) {
        const [sx, sy] = toPx(st.x, st.y)
        ctx.save()
        if (st.kind === 'qa') {
          ctx.strokeStyle = 'rgba(245, 158, 11, 0.25)'
          ctx.lineWidth = 1.2
          ctx.setLineDash([4, 4])
          ctx.beginPath()
          ctx.arc(sx, sy, 3.0 * scale, 0, Math.PI * 2)
          ctx.stroke()
          ctx.setLineDash([])
        }
        ctx.fillStyle = st.kind === 'qa' ? 'rgba(245, 158, 11, 0.14)' : 'rgba(59, 130, 246, 0.14)'
        ctx.strokeStyle = st.kind === 'qa' ? 'rgba(245, 158, 11, 0.65)' : 'rgba(96, 165, 250, 0.65)'
        ctx.lineWidth = 1.2
        ctx.beginPath()
        ctx.arc(sx, sy, Math.max(8, 0.85 * scale), 0, Math.PI * 2)
        ctx.fill()
        ctx.stroke()
        ctx.fillStyle = '#cbd5e1'
        ctx.font = '700 9px ui-monospace, monospace'
        ctx.textAlign = 'center'
        ctx.fillText(st.label, sx, sy + Math.max(18, 1.3 * scale))
        ctx.restore()
      }
    }

    // DC Fast-Charging Dock Pad
    const [dx, dy] = toPx(telemetry.dock.x, telemetry.dock.y)
    const isCharging = telemetry.mission_state === 'CC_CV_CHARGE'
    ctx.save()
    ctx.fillStyle = isCharging ? 'rgba(16, 185, 129, 0.28)' : 'rgba(16, 185, 129, 0.12)'
    ctx.strokeStyle = isCharging ? '#34d399' : 'rgba(16, 185, 129, 0.65)'
    ctx.lineWidth = isCharging ? 2.4 : 1.5
    const ds = 1.9 * scale
    ctx.beginPath()
    ctx.roundRect(dx - ds / 2, dy - ds / 2, ds, ds, 6)
    ctx.fill()
    ctx.stroke()
    ctx.fillStyle = '#34d399'
    ctx.font = '700 10px ui-monospace, monospace'
    ctx.textAlign = 'center'
    ctx.fillText(isCharging ? `${telemetry.dock.phase} CHG` : 'DC DOCK', dx, dy - ds / 2 - 4)
    ctx.font = '700 13px sans-serif'
    ctx.fillText('⚡', dx, dy + 5)
    ctx.restore()

    // Static obstacles
    for (const o of map.obstacles) {
      const [cx, cy] = toPx(o.x, o.y)
      const ow = o.w * scale
      const oh = o.h * scale
      ctx.fillStyle = o.user_added ? '#2b3b52' : '#1b2a3e'
      ctx.strokeStyle = o.user_added ? '#60a5fa' : '#3a5375'
      ctx.lineWidth = 1.5
      ctx.fillRect(cx - ow / 2, cy - oh / 2, ow, oh)
      ctx.strokeRect(cx - ow / 2, cy - oh / 2, ow, oh)
      ctx.save()
      ctx.beginPath()
      ctx.rect(cx - ow / 2, cy - oh / 2, ow, oh)
      ctx.clip()
      ctx.strokeStyle = 'rgba(148, 163, 184, 0.14)'
      ctx.lineWidth = 1
      for (let d = -oh; d < ow + oh; d += 8) {
        ctx.beginPath()
        ctx.moveTo(cx - ow / 2 + d, cy - oh / 2)
        ctx.lineTo(cx - ow / 2 + d - oh, cy + oh / 2)
        ctx.stroke()
      }
      ctx.restore()
    }

    // Dynamic moving obstacles (Forklifts & Workers)
    for (const mob of telemetry.dynamic_obstacles) {
      const [mx, my] = toPx(mob.x, mob.y)
      const rad = Math.max(7, mob.radius * scale)
      ctx.save()
      ctx.translate(mx, my)
      ctx.rotate(-mob.heading)

      // Warning halo
      ctx.strokeStyle = mob.kind === 'forklift' ? 'rgba(245, 158, 11, 0.45)' : 'rgba(251, 146, 60, 0.4)'
      ctx.lineWidth = 1.2
      ctx.setLineDash([3, 3])
      ctx.beginPath()
      ctx.arc(0, 0, rad + 6, 0, Math.PI * 2)
      ctx.stroke()
      ctx.setLineDash([])

      if (mob.kind === 'forklift') {
        ctx.fillStyle = '#f59e0b'
        ctx.strokeStyle = '#78350f'
        ctx.lineWidth = 1.5
        ctx.fillRect(-rad * 0.85, -rad * 0.65, rad * 1.7, rad * 1.3)
        ctx.strokeRect(-rad * 0.85, -rad * 0.65, rad * 1.7, rad * 1.3)
        // Forks
        ctx.strokeStyle = '#e2e8f0'
        ctx.lineWidth = 2
        ctx.beginPath()
        ctx.moveTo(rad * 0.85, -rad * 0.35)
        ctx.lineTo(rad * 1.35, -rad * 0.35)
        ctx.moveTo(rad * 0.85, rad * 0.35)
        ctx.lineTo(rad * 1.35, rad * 0.35)
        ctx.stroke()
      } else {
        ctx.fillStyle = '#fb923c'
        ctx.strokeStyle = '#fff7ed'
        ctx.lineWidth = 1.4
        ctx.beginPath()
        ctx.arc(0, 0, rad * 0.82, 0, Math.PI * 2)
        ctx.fill()
        ctx.stroke()
      }
      ctx.restore()
    }

    // Dead-reckoning odometry drift ghost trail (optional EKF overlay)
    if (showEKF && telemetry.odom_trail.length > 1) {
      ctx.save()
      ctx.strokeStyle = 'rgba(245, 158, 11, 0.52)'
      ctx.lineWidth = 1.6
      ctx.setLineDash([4, 4])
      ctx.beginPath()
      telemetry.odom_trail.forEach(([ox, oy], idx) => {
        const [px, py] = toPx(ox, oy)
        if (idx === 0) ctx.moveTo(px, py)
        else ctx.lineTo(px, py)
      })
      ctx.stroke()
      ctx.restore()

      // EKF fused pose marker
      const [ex, ey] = toPx(telemetry.ekf.x_ekf, telemetry.ekf.y_ekf)
      ctx.strokeStyle = '#e879f9'
      ctx.lineWidth = 2
      ctx.beginPath()
      ctx.arc(ex, ey, 5.5, 0, Math.PI * 2)
      ctx.stroke()
    }

    // Planned A* path
    if (telemetry.path.length > 1) {
      ctx.save()
      ctx.strokeStyle = 'rgba(167, 139, 250, 0.72)'
      ctx.lineWidth = 2.2
      ctx.setLineDash([6, 5])
      ctx.beginPath()
      telemetry.path.forEach(([px, py], idx) => {
        const [sx, sy] = toPx(px, py)
        if (idx === 0) ctx.moveTo(sx, sy)
        else ctx.lineTo(sx, sy)
      })
      ctx.stroke()
      ctx.restore()
    }

    // True driven trail colored by motoring (cyan) vs regen (emerald)
    if (telemetry.trail.length > 1) {
      ctx.lineWidth = 2.6
      ctx.lineCap = 'round'
      for (let i = 1; i < telemetry.trail.length; i++) {
        const p0 = telemetry.trail[i - 1]
        const p1 = telemetry.trail[i]
        const [x0, y0] = toPx(p0.x, p0.y)
        const [x1, y1] = toPx(p1.x, p1.y)
        ctx.strokeStyle = p1.regen ? '#10b981' : '#22d3ee'
        ctx.beginPath()
        ctx.moveTo(x0, y0)
        ctx.lineTo(x1, y1)
        ctx.stroke()
      }
    }

    // Goal beacon
    const [gx, gy] = toPx(map.goal[0], map.goal[1])
    ctx.save()
    const gGrad = ctx.createRadialGradient(gx, gy, 2, gx, gy, 18)
    gGrad.addColorStop(0, 'rgba(16, 185, 129, 0.65)')
    gGrad.addColorStop(1, 'rgba(16, 185, 129, 0)')
    ctx.fillStyle = gGrad
    ctx.beginPath()
    ctx.arc(gx, gy, 18, 0, Math.PI * 2)
    ctx.fill()
    ctx.strokeStyle = '#34d399'
    ctx.lineWidth = 2
    ctx.beginPath()
    ctx.arc(gx, gy, 7, 0, Math.PI * 2)
    ctx.stroke()
    ctx.fillStyle = '#10b981'
    ctx.beginPath()
    ctx.arc(gx, gy, 3.2, 0, Math.PI * 2)
    ctx.fill()
    ctx.restore()

    // LiDAR rays
    const [rx, ry] = toPx(telemetry.pose.x, telemetry.pose.y)
    if (showLidar && telemetry.lidar_points.length > 0) {
      ctx.save()
      ctx.strokeStyle = 'rgba(34, 211, 238, 0.14)'
      ctx.lineWidth = 1
      for (const [hx, hy] of telemetry.lidar_points) {
        const [px, py] = toPx(hx, hy)
        ctx.beginPath()
        ctx.moveTo(rx, ry)
        ctx.lineTo(px, py)
        ctx.stroke()
      }
      ctx.fillStyle = 'rgba(34, 211, 238, 0.68)'
      for (const [hx, hy] of telemetry.lidar_points) {
        const [px, py] = toPx(hx, hy)
        ctx.beginPath()
        ctx.arc(px, py, 2, 0, Math.PI * 2)
        ctx.fill()
      }
      ctx.restore()
    }

    // AMR chassis
    const isRegen = telemetry.battery.power_kw < -0.02
    ctx.save()
    ctx.translate(rx, ry)
    ctx.rotate(-telemetry.pose.yaw)

    const faultStatus = telemetry.ai_health?.status ?? 'HEALTHY'
    const haloColor =
      faultStatus === 'FAULT'
        ? 'rgba(244, 63, 94, 0.48)'
        : telemetry.avoiding_dynamic
          ? 'rgba(245, 158, 11, 0.5)'
          : isRegen || isCharging
            ? 'rgba(16, 185, 129, 0.45)'
            : 'rgba(34, 211, 238, 0.3)'
    ctx.fillStyle = haloColor
    ctx.beginPath()
    ctx.arc(0, 0, 1.05 * scale, 0, Math.PI * 2)
    ctx.fill()

    const rLen = Math.max(18, 1.15 * scale)
    const rWid = Math.max(12, 0.78 * scale)

    ctx.fillStyle = '#090d14'
    const wx = rLen * 0.28
    const wy = rWid * 0.52
    const wL = rLen * 0.28
    const wH = Math.max(3, rWid * 0.18)
    for (const sx of [-wx, wx]) {
      for (const sy of [-wy, wy]) {
        ctx.fillRect(sx - wL / 2, sy - wH / 2, wL, wH)
      }
    }

    ctx.fillStyle = '#1e293b'
    ctx.strokeStyle = isRegen || isCharging ? '#10b981' : '#38bdf8'
    ctx.lineWidth = 2
    ctx.beginPath()
    ctx.roundRect(-rLen / 2, -rWid / 2, rLen, rWid, 4)
    ctx.fill()
    ctx.stroke()

    ctx.fillStyle = isRegen || isCharging ? '#34d399' : '#22d3ee'
    ctx.beginPath()
    ctx.moveTo(rLen / 2 - 2, 0)
    ctx.lineTo(rLen * 0.12, -rWid * 0.28)
    ctx.lineTo(rLen * 0.12, rWid * 0.28)
    ctx.closePath()
    ctx.fill()

    ctx.fillStyle = '#0f172a'
    ctx.strokeStyle = '#22d3ee'
    ctx.lineWidth = 1.4
    ctx.beginPath()
    ctx.arc(0, 0, Math.max(3.5, rWid * 0.2), 0, Math.PI * 2)
    ctx.fill()
    ctx.stroke()
    ctx.restore()

    ctx.strokeStyle = '#334e70'
    ctx.lineWidth = 2
    ctx.strokeRect(offsetX, offsetY, map.width_m * scale, map.height_m * scale)
  }, [map, telemetry, showLidar, showEKF, canvasSize])

  const pointerToWorld = (e: React.MouseEvent<HTMLCanvasElement>): [number, number] | null => {
    const rect = e.currentTarget.getBoundingClientRect()
    const mx = e.clientX - rect.left
    const my = e.clientY - rect.top
    const pad = 16
    const drawW = canvasSize.w - pad * 2
    const drawH = canvasSize.h - pad * 2
    const scale = Math.min(drawW / map.width_m, drawH / map.height_m)
    const offsetX = pad + (drawW - map.width_m * scale) * 0.5
    const offsetY = pad + (drawH - map.height_m * scale) * 0.5
    const wx = (mx - offsetX) / scale
    const wy = map.height_m - (my - offsetY) / scale
    if (wx < 0 || wx > map.width_m || wy < 0 || wy > map.height_m) return null
    return [wx, wy]
  }

  return (
    <div ref={containerRef} className="canvas-frame">
      <canvas
        ref={canvasRef}
        style={{ width: '100%', height: '100%', display: 'block', cursor: tool === 'erase' ? 'not-allowed' : 'crosshair' }}
        onMouseMove={(e) => setHoverCoord(pointerToWorld(e))}
        onMouseLeave={() => setHoverCoord(null)}
        onClick={(e) => {
          const pt = pointerToWorld(e)
          if (pt) onMapClick(pt[0], pt[1])
        }}
      />
      <div className="canvas-overlay-coord">
        {hoverCoord
          ? `X: ${hoverCoord[0].toFixed(1)}m  Y: ${hoverCoord[1].toFixed(1)}m  |  Tool: ${tool.toUpperCase()}`
          : `EKF Err: ${telemetry.ekf.err_ekf_m.toFixed(2)}m vs Odom: ${telemetry.ekf.err_odom_m.toFixed(2)}m`}
      </div>
      <div className="canvas-overlay-badge">
        {telemetry.mission_state === 'CC_CV_CHARGE'
          ? `⚡ ${telemetry.dock.phase} CHARGING ${telemetry.dock.charge_current_a.toFixed(1)} A`
          : telemetry.avoiding_dynamic
            ? 'DWA AVOIDING OBSTACLE'
            : telemetry.battery.power_kw < -0.02
              ? `REGEN +${Math.abs(telemetry.battery.power_kw).toFixed(2)} kW`
              : `DRIVE ${telemetry.battery.power_kw.toFixed(2)} kW`}
      </div>
    </div>
  )
}
