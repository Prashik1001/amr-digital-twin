import React, { useEffect, useRef } from 'react'
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import type { ArenaMapData, TelemetryData } from '../types'

interface Props {
  map: ArenaMapData
  telemetry: TelemetryData
  showLidar: boolean
}

export const ArenaScene3D: React.FC<Props> = ({ map, telemetry, showLidar }) => {
  const mountRef = useRef<HTMLDivElement | null>(null)
  const sceneRef = useRef<{
    scene: THREE.Scene
    robot: THREE.Group
    halo: THREE.Mesh
    lidarLines: THREE.LineSegments
    pathLine: THREE.Line
    trailLine: THREE.Line
    staticGroup: THREE.Group
    goalRing: THREE.Mesh
    wheels: THREE.Mesh[]
  } | null>(null)

  // Initialize Three.js scene once
  useEffect(() => {
    const container = mountRef.current
    if (!container) return

    const scene = new THREE.Scene()
    scene.background = new THREE.Color('#070d16')
    scene.fog = new THREE.Fog('#070d16', 40, 95)

    const camera = new THREE.PerspectiveCamera(46, container.clientWidth / Math.max(1, container.clientHeight), 0.1, 200)
    camera.position.set(map.width_m * 0.5, 22, map.height_m * 0.95)

    const renderer = new THREE.WebGLRenderer({ antialias: true })
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2))
    renderer.setSize(container.clientWidth, container.clientHeight)
    container.innerHTML = ''
    container.appendChild(renderer.domElement)

    const controls = new OrbitControls(camera, renderer.domElement)
    controls.target.set(map.width_m * 0.5, 0, map.height_m * 0.5)
    controls.enableDamping = true
    controls.maxPolarAngle = Math.PI * 0.47
    controls.minDistance = 8
    controls.maxDistance = 65
    controls.update()

    // Lights
    scene.add(new THREE.AmbientLight('#b8cde8', 0.75))
    const dirLight = new THREE.DirectionalLight('#ffffff', 1.1)
    dirLight.position.set(18, 30, 14)
    scene.add(dirLight)
    const rimLight = new THREE.DirectionalLight('#22d3ee', 0.45)
    rimLight.position.set(-10, 12, -10)
    scene.add(rimLight)

    // Arena floor & grid
    const floorGeo = new THREE.PlaneGeometry(map.width_m, map.height_m)
    const floorMat = new THREE.MeshStandardMaterial({ color: '#0d1624', roughness: 0.9, metalness: 0.1 })
    const floor = new THREE.Mesh(floorGeo, floorMat)
    floor.rotation.x = -Math.PI / 2
    floor.position.set(map.width_m / 2, 0, map.height_m / 2)
    scene.add(floor)

    const grid = new THREE.GridHelper(Math.max(map.width_m, map.height_m), Math.max(map.width_m, map.height_m) / 2, '#2c4463', '#162436')
    grid.position.set(map.width_m / 2, 0.01, map.height_m / 2)
    scene.add(grid)

    const staticGroup = new THREE.Group()
    scene.add(staticGroup)

    // Goal ring
    const goalRing = new THREE.Mesh(
      new THREE.TorusGeometry(0.75, 0.11, 10, 28),
      new THREE.MeshBasicMaterial({ color: '#10b981' }),
    )
    goalRing.rotation.x = Math.PI / 2
    goalRing.position.set(map.goal[0], 0.14, map.height_m - map.goal[1])
    scene.add(goalRing)

    // AMR Robot 3D model
    const robot = new THREE.Group()
    const body = new THREE.Mesh(
      new THREE.BoxGeometry(1.15, 0.38, 0.78),
      new THREE.MeshStandardMaterial({ color: '#1e293b', roughness: 0.4, metalness: 0.65 }),
    )
    body.position.y = 0.34
    robot.add(body)

    const cap = new THREE.Mesh(
      new THREE.BoxGeometry(0.92, 0.12, 0.62),
      new THREE.MeshStandardMaterial({ color: '#0ea5e9', roughness: 0.3, metalness: 0.4 }),
    )
    cap.position.y = 0.58
    robot.add(cap)

    const turret = new THREE.Mesh(
      new THREE.CylinderGeometry(0.16, 0.18, 0.18, 20),
      new THREE.MeshStandardMaterial({ color: '#22d3ee', emissive: '#0891b2', emissiveIntensity: 0.65 }),
    )
    turret.position.set(0.12, 0.72, 0)
    robot.add(turret)

    const wheelGeo = new THREE.CylinderGeometry(0.15, 0.15, 0.1, 16)
    wheelGeo.rotateX(Math.PI / 2)
    const wheelMat = new THREE.MeshStandardMaterial({ color: '#090d14', roughness: 0.85 })
    const wheels: THREE.Mesh[] = []
    for (const [wx, wz] of [
      [-0.36, -0.41],
      [-0.36, 0.41],
      [0.36, -0.41],
      [0.36, 0.41],
    ]) {
      const w = new THREE.Mesh(wheelGeo, wheelMat)
      w.position.set(wx, 0.15, wz)
      robot.add(w)
      wheels.push(w)
    }

    const halo = new THREE.Mesh(
      new THREE.RingGeometry(0.75, 0.96, 32),
      new THREE.MeshBasicMaterial({ color: '#22d3ee', transparent: true, opacity: 0.55, side: THREE.DoubleSide }),
    )
    halo.rotation.x = -Math.PI / 2
    halo.position.y = 0.04
    robot.add(halo)
    scene.add(robot)

    // Dynamic LiDAR rays
    const lidarLines = new THREE.LineSegments(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: '#22d3ee', transparent: true, opacity: 0.4 }),
    )
    scene.add(lidarLines)

    // Planned path ribbon
    const pathLine = new THREE.Line(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: '#a78bfa' }),
    )
    scene.add(pathLine)

    // Driven trail
    const trailLine = new THREE.Line(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: '#22d3ee' }),
    )
    scene.add(trailLine)

    sceneRef.current = { scene, robot, halo, lidarLines, pathLine, trailLine, staticGroup, goalRing, wheels }

    let animId = 0
    const renderLoop = () => {
      animId = requestAnimationFrame(renderLoop)
      controls.update()
      renderer.render(scene, camera)
    }
    renderLoop()

    const ro = new ResizeObserver(() => {
      const w = container.clientWidth
      const h = Math.max(1, container.clientHeight)
      camera.aspect = w / h
      camera.updateProjectionMatrix()
      renderer.setSize(w, h)
    })
    ro.observe(container)

    return () => {
      cancelAnimationFrame(animId)
      ro.disconnect()
      controls.dispose()
      renderer.dispose()
      sceneRef.current = null
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [])

  // Rebuild static obstacles & sloped ramps whenever map changes
  useEffect(() => {
    const ctx = sceneRef.current
    if (!ctx) return

    while (ctx.staticGroup.children.length > 0) {
      ctx.staticGroup.remove(ctx.staticGroup.children[0])
    }

    for (const o of map.obstacles) {
      const mesh = new THREE.Mesh(
        new THREE.BoxGeometry(o.w, o.height_m, o.h),
        new THREE.MeshStandardMaterial({
          color: o.user_added ? '#3b82f6' : '#24344c',
          roughness: 0.55,
          metalness: 0.35,
        }),
      )
      mesh.position.set(o.x, o.height_m / 2, map.height_m - o.y)
      ctx.staticGroup.add(mesh)
    }

    for (const r of map.ramps) {
      const isUp = r.grade_deg >= 0
      const rampH = Math.min(1.8, Math.tan(Math.abs((r.grade_deg * Math.PI) / 180)) * r.w)
      const plate = new THREE.Mesh(
        new THREE.BoxGeometry(r.w, 0.14, r.h),
        new THREE.MeshStandardMaterial({
          color: isUp ? '#d97706' : '#059669',
          transparent: true,
          opacity: 0.55,
          roughness: 0.7,
        }),
      )
      plate.position.set(r.x, Math.max(0.08, rampH * 0.25), map.height_m - r.y)
      const slopeRad = (r.grade_deg * Math.PI) / 180
      plate.rotation.z = slopeRad * 0.55
      ctx.staticGroup.add(plate)
    }

    ctx.goalRing.position.set(map.goal[0], 0.14, map.height_m - map.goal[1])
  }, [map])

  // Update robot pose, LiDAR, path, and trail on each telemetry frame
  useEffect(() => {
    const ctx = sceneRef.current
    if (!ctx) return

    const rz = map.height_m - telemetry.pose.y
    ctx.robot.position.set(telemetry.pose.x, 0, rz)
    ctx.robot.rotation.order = 'YXZ'
    ctx.robot.rotation.y = telemetry.pose.yaw
    ctx.robot.rotation.z = (telemetry.pose.grade_deg * Math.PI) / 180 * 0.6

    const isRegen = telemetry.battery.power_kw < -0.02
    const isFault = telemetry.ai_health?.status === 'FAULT'
    const haloMat = ctx.halo.material as THREE.MeshBasicMaterial
    haloMat.color.set(isFault ? '#f43f5e' : isRegen ? '#10b981' : '#22d3ee')

    for (const w of ctx.wheels) {
      w.rotation.z -= telemetry.pose.v * 0.3
    }

    // LiDAR rays
    ctx.lidarLines.visible = showLidar
    if (showLidar && telemetry.lidar_points.length > 0) {
      const verts: number[] = []
      for (const [hx, hy] of telemetry.lidar_points) {
        verts.push(telemetry.pose.x, 0.72, rz, hx, 0.45, map.height_m - hy)
      }
      ctx.lidarLines.geometry.dispose()
      const g = new THREE.BufferGeometry()
      g.setAttribute('position', new THREE.Float32BufferAttribute(verts, 3))
      ctx.lidarLines.geometry = g
    }

    // A* Path
    if (telemetry.path.length > 1) {
      const verts: number[] = []
      for (const [px, py] of telemetry.path) {
        verts.push(px, 0.12, map.height_m - py)
      }
      ctx.pathLine.geometry.dispose()
      const g = new THREE.BufferGeometry()
      g.setAttribute('position', new THREE.Float32BufferAttribute(verts, 3))
      ctx.pathLine.geometry = g
    }

    // Trail
    if (telemetry.trail.length > 1) {
      const verts: number[] = []
      for (const pt of telemetry.trail) {
        verts.push(pt.x, 0.16, map.height_m - pt.y)
      }
      ctx.trailLine.geometry.dispose()
      const g = new THREE.BufferGeometry()
      g.setAttribute('position', new THREE.Float32BufferAttribute(verts, 3))
      ctx.trailLine.geometry = g
    }
  }, [map, telemetry, showLidar])

  return (
    <div className="canvas-frame">
      <div ref={mountRef} style={{ width: '100%', height: '100%' }} />
      <div className="canvas-overlay-coord">3D Orbit View — Drag to rotate • Scroll to zoom • Right-drag to pan</div>
      <div className="canvas-overlay-badge">
        {telemetry.battery.power_kw < -0.02
          ? `REGEN +${Math.abs(telemetry.battery.power_kw).toFixed(2)} kW`
          : `DRIVE ${telemetry.battery.power_kw.toFixed(2)} kW`}
      </div>
    </div>
  )
}
