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
    dynamicGroup: THREE.Group
    dockGroup: THREE.Group
    goalRing: THREE.Mesh
    wheels: THREE.Mesh[]
  } | null>(null)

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

    scene.add(new THREE.AmbientLight('#b8cde8', 0.75))
    const dirLight = new THREE.DirectionalLight('#ffffff', 1.1)
    dirLight.position.set(18, 30, 14)
    scene.add(dirLight)
    const rimLight = new THREE.DirectionalLight('#22d3ee', 0.45)
    rimLight.position.set(-10, 12, -10)
    scene.add(rimLight)

    const floor = new THREE.Mesh(
      new THREE.PlaneGeometry(map.width_m, map.height_m),
      new THREE.MeshStandardMaterial({ color: '#0d1624', roughness: 0.9, metalness: 0.1 }),
    )
    floor.rotation.x = -Math.PI / 2
    floor.position.set(map.width_m / 2, 0, map.height_m / 2)
    scene.add(floor)

    const grid = new THREE.GridHelper(
      Math.max(map.width_m, map.height_m),
      Math.max(map.width_m, map.height_m) / 2,
      '#2c4463',
      '#162436',
    )
    grid.position.set(map.width_m / 2, 0.01, map.height_m / 2)
    scene.add(grid)

    const staticGroup = new THREE.Group()
    const dynamicGroup = new THREE.Group()
    const dockGroup = new THREE.Group()
    scene.add(staticGroup, dynamicGroup, dockGroup)

    // Charging Dock Pillar
    const pad = new THREE.Mesh(
      new THREE.BoxGeometry(2.0, 0.08, 2.0),
      new THREE.MeshStandardMaterial({ color: '#065f46', emissive: '#059669', emissiveIntensity: 0.35 }),
    )
    const pillar = new THREE.Mesh(
      new THREE.BoxGeometry(0.45, 1.8, 0.45),
      new THREE.MeshStandardMaterial({ color: '#10b981', roughness: 0.4, metalness: 0.5 }),
    )
    pillar.position.set(-0.8, 0.9, 0)
    dockGroup.add(pad, pillar)

    const goalRing = new THREE.Mesh(
      new THREE.TorusGeometry(0.75, 0.11, 10, 28),
      new THREE.MeshBasicMaterial({ color: '#10b981' }),
    )
    goalRing.rotation.x = Math.PI / 2
    scene.add(goalRing)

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

    const lidarLines = new THREE.LineSegments(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: '#22d3ee', transparent: true, opacity: 0.4 }),
    )
    const pathLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: '#a78bfa' }))
    const trailLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: '#22d3ee' }))
    scene.add(lidarLines, pathLine, trailLine)

    sceneRef.current = { scene, robot, halo, lidarLines, pathLine, trailLine, staticGroup, dynamicGroup, dockGroup, goalRing, wheels }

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
      plate.rotation.z = ((r.grade_deg * Math.PI) / 180) * 0.55
      ctx.staticGroup.add(plate)
    }

    ctx.goalRing.position.set(map.goal[0], 0.14, map.height_m - map.goal[1])
  }, [map])

  useEffect(() => {
    const ctx = sceneRef.current
    if (!ctx) return

    ctx.dockGroup.position.set(telemetry.dock.x, 0.04, map.height_m - telemetry.dock.y)

    const rz = map.height_m - telemetry.pose.y
    ctx.robot.position.set(telemetry.pose.x, 0, rz)
    ctx.robot.rotation.order = 'YXZ'
    ctx.robot.rotation.y = telemetry.pose.yaw
    ctx.robot.rotation.z = ((telemetry.pose.grade_deg * Math.PI) / 180) * 0.6

    const isRegen = telemetry.battery.power_kw < -0.02 || telemetry.mission_state === 'CC_CV_CHARGE'
    const isFault = telemetry.ai_health?.status === 'FAULT'
    const haloMat = ctx.halo.material as THREE.MeshBasicMaterial
    haloMat.color.set(isFault ? '#f43f5e' : telemetry.avoiding_dynamic ? '#f59e0b' : isRegen ? '#10b981' : '#22d3ee')

    for (const w of ctx.wheels) {
      w.rotation.z -= telemetry.pose.v * 0.3
    }

    // Dynamic moving obstacles in 3D
    while (ctx.dynamicGroup.children.length > 0) {
      ctx.dynamicGroup.remove(ctx.dynamicGroup.children[0])
    }
    for (const mob of telemetry.dynamic_obstacles) {
      if (mob.kind === 'forklift') {
        const mesh = new THREE.Mesh(
          new THREE.BoxGeometry(1.4, 1.15, 0.95),
          new THREE.MeshStandardMaterial({ color: '#f59e0b', roughness: 0.45, metalness: 0.35 }),
        )
        mesh.position.set(mob.x, 0.58, map.height_m - mob.y)
        mesh.rotation.y = mob.heading
        ctx.dynamicGroup.add(mesh)
      } else {
        const mesh = new THREE.Mesh(
          new THREE.CylinderGeometry(0.32, 0.36, 1.6, 14),
          new THREE.MeshStandardMaterial({ color: '#fb923c', roughness: 0.6 }),
        )
        mesh.position.set(mob.x, 0.8, map.height_m - mob.y)
        ctx.dynamicGroup.add(mesh)
      }
    }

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
        {telemetry.mission_state === 'CC_CV_CHARGE'
          ? `⚡ ${telemetry.dock.phase} CHARGING`
          : telemetry.battery.power_kw < -0.02
            ? `REGEN +${Math.abs(telemetry.battery.power_kw).toFixed(2)} kW`
            : `DRIVE ${telemetry.battery.power_kw.toFixed(2)} kW`}
      </div>
    </div>
  )
}
