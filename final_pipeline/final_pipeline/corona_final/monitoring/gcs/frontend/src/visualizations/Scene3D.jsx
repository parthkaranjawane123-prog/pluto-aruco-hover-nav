import { useEffect, useRef } from 'react'
import { interpolatePose } from './interpolate.js'


const COL = { floor: '#1d1e21', grid: '#2a2c30', major: '#34373c', frame: '#4c4f55', text: '#8c8f89', err: '#f0604f' }
const D = 8

export const PRESETS = {
  iso: { yaw: 0.65, pitch: 0.55 },
  top: { yaw: 0, pitch: 1.5 },
  front: { yaw: 0, pitch: 0.06 },
  side: { yaw: 1.5708, pitch: 0.06 },
}

export default function Scene3D({ arena, drones, mission, trails, view, setView, show, sep, smooth = false }) {
  const ref = useRef(null)
  const displayed = useRef({})
  const viewRef = useRef(view)
  viewRef.current = view

  useEffect(() => {
    const cv = ref.current
    const start = performance.now()
    const from = displayed.current
    let frame
    const draw = (now) => {
    const fraction = smooth ? Math.min(1, (now - start) / 100) : 1
    const dpr = window.devicePixelRatio || 1
    const w = cv.clientWidth, h = cv.clientHeight
    if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr) }
    const g = cv.getContext('2d')
    g.setTransform(dpr, 0, 0, dpr, 0, 0)
    g.clearRect(0, 0, w, h)

    const { x_min: x0, x_max: x1, y_min: y0, y_max: y1 } = arena
    const zMax = arena.z_max || 2
    const c = [(x0 + x1) / 2, (y0 + y1) / 2, zMax * 0.35]
    const span = Math.max(x1 - x0, y1 - y0, zMax)
    const zoom = (Math.min(w, h) / (span * 0.98)) * view.zoom
    const cy = Math.cos(view.yaw), sy = Math.sin(view.yaw), cp = Math.cos(view.pitch), sp = Math.sin(view.pitch)
    const P = (x, y, z = 0) => {
      const X = x - c[0], Y = y - c[1], Z = z - c[2]
      const a = X * cy - Y * sy, b = X * sy + Y * cy
      const up = b * sp + Z * cp
      const depth = D + b * cp - Z * sp
      const k = (zoom * D) / depth
      return [w / 2 + a * k, h / 2 - up * k + h * 0.03, depth]
    }
    const line = (pts, style, width = 1, dash = []) => {
      g.beginPath(); pts.forEach((p, i) => (i ? g.lineTo(p[0], p[1]) : g.moveTo(p[0], p[1])))
      g.strokeStyle = style; g.lineWidth = width; g.setLineDash(dash); g.stroke(); g.setLineDash([])
    }

    const corners = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
    g.beginPath(); corners.forEach(([x, y], i) => { const p = P(x, y, 0); i ? g.lineTo(p[0], p[1]) : g.moveTo(p[0], p[1]) }); g.closePath()
    g.fillStyle = COL.floor; g.fill()
    for (let x = Math.ceil(x0 * 2) / 2; x <= x1 + 1e-6; x += 0.5) line([P(x, y0), P(x, y1)], Number.isInteger(x) ? COL.major : COL.grid)
    for (let y = Math.ceil(y0 * 2) / 2; y <= y1 + 1e-6; y += 0.5) line([P(x0, y), P(x1, y)], Number.isInteger(y) ? COL.major : COL.grid)
    line([...corners, corners[0]].map(([x, y]) => P(x, y, 0)), COL.frame, 2)
    ;(arena.home || []).forEach(([hx, hy]) => line([[-.12, -.12], [.12, -.12], [.12, .12], [-.12, .12], [-.12, -.12]].map(([a, b]) => P(hx + a, hy + b)), '#4c4f55', 1.2, [3, 3]))

    line([...corners, corners[0]].map(([x, y]) => P(x, y, zMax)), '#36383d', 1)
    corners.forEach(([x, y]) => line([P(x, y, 0), P(x, y, zMax)], '#36383d', 1))
    g.font = '11px "Manrope Variable", system-ui, sans-serif'; g.fillStyle = COL.text
    const rx = x0, ry = y0
    for (let z = 0.5; z <= zMax + 1e-6; z += 0.5) { const p = P(rx, ry, z); g.textAlign = 'right'; g.fillText(`${z} m`, p[0] - 6, p[1] + 4); line([[p[0] - 3, p[1]], [p[0] + 3, p[1]]], COL.text) }
    ;[[x1, y0, 'x'], [x0, y1, 'y']].forEach(([x, y, t]) => { const p = P(x, y, 0); g.textAlign = 'center'; g.fillStyle = '#8c8f89'; g.fillText(t === 'x' ? `x → ${x1} m` : `y → ${y1} m`, p[0], p[1] + 15) })

    const active = mission?.active_drones?.length ? mission.active_drones : drones.map((d) => d.id)
    const zOf = (d) => d.target?.z ?? d.pose?.z ?? 1
    if (show.planned) {
      drones.forEach((d) => {
        const p = mission?.planned?.[String(d.id)]
        if (!p || p.length < 2 || !active.includes(d.id)) return
        const pts = p.map((q) => P(q[0], q[1], q.length > 2 ? q[2] : zOf(d)))
        g.globalAlpha = 0.9; line(pts, d.color, 2.2, [9, 6]); g.globalAlpha = 1
        if (p.length <= 12) pts.forEach((q) => { g.beginPath(); g.arc(q[0], q[1], 3.4, 0, 7); g.fillStyle = d.color; g.fill() })
      })
    }
    if (show.actual) {
      drones.forEach((d) => {
        const t = trails?.[d.id]
        if (!t || t.length < 2) return
        if (show.shadow) { g.globalAlpha = 0.28; line(t.map((q) => P(q[0], q[1], 0)), d.color, 1.5); g.globalAlpha = 1 }
        line(t.map((q) => P(q[0], q[1], q[2] || 0)), d.color, 3)
      })
    }
    if (show.targets) {
      drones.forEach((d) => {
        if (!d.target || !d.armed || !active.includes(d.id)) return
        const p = P(d.target.x, d.target.y, d.target.z ?? 0)
        g.beginPath(); g.arc(p[0], p[1], 7, 0, 7); g.strokeStyle = d.color; g.lineWidth = 1.8; g.stroke()
      })
    }
    if (show.distances) {
      const ps = drones.filter((d) => d.pose && active.includes(d.id))
      const dist = (a, b) => Math.hypot(a.pose.x - b.pose.x, a.pose.y - b.pose.y, (a.pose.z || 0) - (b.pose.z || 0))
      const pairs = new Map()
      ps.forEach((a, i) => {
        const near = ps.map((b, j) => ({ j, r: dist(a, b) })).filter((q) => q.j !== i).sort((u, v) => u.r - v.r)
        if (!near.length) return
        near.slice(0, 2).filter((q) => q.r <= near[0].r * 1.6).forEach((q) => pairs.set([i, q.j].sort().join(','), q.r))
      })
      const warn = sep?.warn_m ?? 0.5, crit = sep?.critical_m ?? 0.3
      g.font = '700 11px "Manrope Variable", system-ui, sans-serif'; g.textAlign = 'center'
      pairs.forEach((r, k) => {
        const [i, j] = k.split(',').map(Number), a = ps[i].pose, b = ps[j].pose
        const col = r < crit ? COL.err : r < warn ? '#f0b44f' : '#9fa29c'
        const pa = P(a.x, a.y, a.z || 0), pb = P(b.x, b.y, b.z || 0)
        line([pa, pb], col, r < warn ? 2.2 : 1.4, r < warn ? [] : [6, 4])
        const m = P((a.x + b.x) / 2, (a.y + b.y) / 2, ((a.z || 0) + (b.z || 0)) / 2), t = `${Math.round(r * 100)} cm`
        const tw = g.measureText(t).width + 8
        g.fillStyle = 'rgba(20,21,22,.85)'; g.fillRect(m[0] - tw / 2, m[1] - 9, tw, 16)
        g.fillStyle = col; g.fillText(t, m[0], m[1] + 3)
      })
    }
    const items = drones.filter((d) => d.pose).map((d) => {
      const pose = smooth && d.camera.state === 'in_view'
        ? interpolatePose(from[d.id], d.pose, fraction) : d.pose
      displayed.current = { ...displayed.current, [d.id]: pose }
      return { d, pose, p: P(pose.x, pose.y, pose.z), f: P(pose.x, pose.y, 0) }
    })
    items.sort((a, b) => b.p[2] - a.p[2])
    items.forEach(({ d, pose, p, f }) => {
      const lost = d.camera.state !== 'in_view'
      const out = !active.includes(d.id)
      const col = out ? '#7d807a' : d.color
      line([f, p], col, 1.3, [2, 4])
      g.beginPath(); g.ellipse(f[0], f[1], 9, 4, 0, 0, 7); g.fillStyle = 'rgba(0,0,0,.45)'; g.fill()
      const yaw = ((d.pose.yaw || 0) * Math.PI) / 180
      line([p, P(pose.x + 0.28 * Math.cos(yaw), pose.y + 0.28 * Math.sin(yaw), pose.z)], col, 2.5)
      g.globalAlpha = lost ? 0.55 : 1
      g.beginPath(); g.arc(p[0], p[1], 12, 0, 7); g.fillStyle = col; g.fill()
      g.fillStyle = '#141516'; g.font = '800 12px "Manrope Variable", system-ui, sans-serif'; g.textAlign = 'center'; g.fillText(String(d.id), p[0], p[1] + 4.2)
      g.globalAlpha = 1
      if (lost) { g.beginPath(); g.arc(p[0], p[1], 18, 0, 7); g.strokeStyle = COL.err; g.lineWidth = 2; g.setLineDash([4, 4]); g.stroke(); g.setLineDash([]) }
      g.font = '11px "Manrope Variable", system-ui, sans-serif'; g.fillStyle = '#d9d9d3'; g.textAlign = 'left'; g.fillText(`z ${d.pose.z.toFixed(2)} m`, p[0] + 17, p[1] + 4)
    })
    if (smooth && fraction < 1) frame = requestAnimationFrame(draw)
    }
    draw(start)
    return () => cancelAnimationFrame(frame)
  })

  useEffect(() => {
    const cv = ref.current
    const pts = new Map()
    let pinch = null
    const clampZ = (z) => Math.max(0.4, Math.min(4, z))
    const dist = () => { const [a, b] = [...pts.values()]; return Math.hypot(a.x - b.x, a.y - b.y) }
    const down = (e) => {
      cv.setPointerCapture(e.pointerId)
      pts.set(e.pointerId, { x: e.clientX, y: e.clientY })
      if (pts.size === 2) pinch = { d0: dist(), zoom0: viewRef.current.zoom }
      cv.style.cursor = 'grabbing'
    }
    const move = (e) => {
      const last = pts.get(e.pointerId)
      if (!last) return
      pts.set(e.pointerId, { x: e.clientX, y: e.clientY })
      const v = viewRef.current
      if (pts.size >= 2 && pinch) {
        if (pinch.d0 > 0) setView({ ...v, zoom: clampZ(pinch.zoom0 * dist() / pinch.d0) })
        return
      }
      const dx = e.clientX - last.x, dy = e.clientY - last.y
      setView({ ...v, yaw: v.yaw + dx * 0.008, pitch: Math.max(0.04, Math.min(1.52, v.pitch + dy * 0.006)) })
    }
    const up = (e) => {
      pts.delete(e.pointerId)
      if (pts.size < 2) pinch = null
      if (!pts.size) cv.style.cursor = 'grab'
    }
    const wheel = (e) => { e.preventDefault(); const v = viewRef.current; setView({ ...v, zoom: clampZ(v.zoom * Math.exp(-e.deltaY * 0.0012)) }) }
    cv.addEventListener('pointerdown', down); cv.addEventListener('pointermove', move); cv.addEventListener('pointerup', up); cv.addEventListener('pointercancel', up)
    cv.addEventListener('wheel', wheel, { passive: false })
    return () => { cv.removeEventListener('pointerdown', down); cv.removeEventListener('pointermove', move); cv.removeEventListener('pointerup', up); cv.removeEventListener('pointercancel', up); cv.removeEventListener('wheel', wheel) }
  }, [setView])

  return <canvas ref={ref} className="scene3d" role="img" aria-label="3D view. Drag to rotate, pinch or scroll to zoom. Use the view buttons for fixed angles." />
}
