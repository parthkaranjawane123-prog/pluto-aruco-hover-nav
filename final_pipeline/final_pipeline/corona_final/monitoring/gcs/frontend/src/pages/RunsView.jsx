import { useEffect, useMemo, useRef, useState } from 'react'
import { getRunReport, getRuns } from '../services/api.js'

const COLORS = ['#7fd4c1', '#f0b44c', '#c79bf2', '#f07f6a', '#8ed081', '#6fb3f2', '#e8d37a', '#f29bc4']
const color = (d) => COLORS[(parseInt(String(d).replace(/\D/g, ''), 10) - 1 + COLORS.length) % COLORS.length]
const fmtStamp = (s) => `${s.slice(6, 8)}/${s.slice(4, 6)} ${s.slice(9, 11)}:${s.slice(11, 13)}:${s.slice(13, 15)}`
const f1 = (v) => (v == null ? '–' : v.toFixed(1))

export default function RunsView({ token }) {
  const [deleteMode, setDeleteMode] = useState(false)
  const [selected, setSelected] = useState([])
  const [deleting, setDeleting] = useState(false)
  const [runs, setRuns] = useState(null)
  const [err, setErr] = useState('')
  const [kind, setKind] = useState('all')
  const [flownOnly, setFlownOnly] = useState(true)
  const [open, setOpen] = useState(null)
  const load = () => { setErr(''); getRuns(token).then((r) => setRuns(r.runs)).catch((e) => setErr(e.message)) }
  useEffect(load, [token])
  const shown = (runs || []).filter((r) => (kind === 'all' || r.kind === kind) && (!flownOnly || r.flown))

  const deleteSelected = async (ids = selected) => {
    if (!ids.length || !window.confirm(`Delete ${ids.length} runs?`)) return
    setDeleting(true)
    try {
      const response = await fetch('/api/runs/delete', { method: 'POST', headers: { 'Content-Type': 'application/json', Authorization: `Bearer ${token}` }, body: JSON.stringify({ ids }) })
      const data = await response.json()
      if (!response.ok) throw new Error(data.detail || 'Delete failed')
      setSelected([]); setDeleteMode(false); setOpen(null); load()
    } catch (e) { setErr(e.message) } finally { setDeleting(false) }
  }
  return (
    <section className="runs-page">
      <header className="runs-head">
        <div><h2>Runs</h2><p>Pick a run to open its report: 3D view and errors from the planned path.</p></div>
        <div className="runs-actions">
          {!deleteMode ? <button className="chip" onClick={() => { setDeleteMode(true); setSelected([]) }}>Delete</button> : <>
            <span className="run-selection-count">{selected.length} selected</span>
            <button className="chip" disabled={deleting} onClick={() => { setDeleteMode(false); setSelected([]) }}>Cancel</button>
            <button className="chip danger" disabled={!selected.length || deleting} onClick={() => deleteSelected()}>{deleting ? 'Deleting…' : 'Delete selected'}</button>
            <button className="chip danger" disabled={!runs?.length || deleting} onClick={() => deleteSelected(runs.map(r => r.id))}>Delete all</button>
          </>}
        </div>
      </header>
        <div className="runs-filters">
          {['all', 'real', 'gazebo'].map((k) => <button key={k} className={`chip ${kind === k ? 'on' : ''}`} onClick={() => setKind(k)}>{k === 'all' ? 'All' : k === 'real' ? 'Real drones' : 'Gazebo'}</button>)}
          <label className="runs-check"><input type="checkbox" checked={flownOnly} onChange={(e) => setFlownOnly(e.target.checked)} /> Only runs that flew a mission</label>
          <button className="chip" onClick={load}>Refresh</button>
        </div>
      {err && <div className="runs-err">{err}</div>}
      {!runs && !err && <div className="runs-empty">Loading runs…</div>}
      {runs && !shown.length && <div className="runs-empty">No runs match.</div>}
      <div className="runs-list">
        {shown.map((r) => (
          <div key={r.id} className={`run-row ${deleteMode ? 'selecting' : ''} ${selected.includes(r.id) ? 'selected' : ''}`}
            role="button" tabIndex={0}
            onClick={() => { if (deleting) return; deleteMode ? setSelected(prev => prev.includes(r.id) ? prev.filter(id => id !== r.id) : [...prev, r.id]) : setOpen(r) }}
            onKeyDown={e => { if (e.target === e.currentTarget && (e.key === 'Enter' || e.key === ' ')) { e.preventDefault(); e.currentTarget.click() } }}>
            {deleteMode && <input type="checkbox" disabled={deleting} aria-label={`Select ${r.label} ${r.stamp}`} checked={selected.includes(r.id)} onClick={e => e.stopPropagation()} onChange={e => setSelected(prev => e.target.checked ? [...prev, r.id] : prev.filter(id => id !== r.id))} />}
            <span className={`run-kind ${r.kind}`}>{r.kind === 'real' ? 'Real' : 'Gazebo'}</span>
            <b>{r.label}</b>
            <span className="run-time">{fmtStamp(r.stamp)}</span>
            <span className="run-drones">{r.drones.map((d) => <i key={d} style={{ background: color(d) }}>{d.slice(5)}</i>)}</span>
            {!r.flown && <span className="run-note">no mission</span>}
          </div>
        ))}
      </div>
      {open && <RunReport run={open} token={token} onClose={() => setOpen(null)} />}
    </section>
  )
}

function RunReport({ run, token, onClose }) {
  const [rep, setRep] = useState(null)
  const [err, setErr] = useState('')
  const [view, setView] = useState({ yaw: 0.65, pitch: 0.55, zoom: 1 })
  const [cursor, setCursor] = useState(null)
  useEffect(() => { getRunReport(token, run.id).then(setRep).catch((e) => setErr(e.message)) }, [run.id, token])
  useEffect(() => { const k = (e) => e.key === 'Escape' && onClose(); window.addEventListener('keydown', k); return () => window.removeEventListener('keydown', k) }, [onClose])
  const names = rep ? Object.keys(rep.drones) : []

  return (
    <div className="modal-bg" onMouseDown={(e) => e.target === e.currentTarget && onClose()}>
      <div className="modal run-modal" role="dialog" aria-modal="true" aria-label="Run report">
        <header className="md-head">
          <div><h2>{run.label} · {fmtStamp(run.stamp)}</h2><p>{run.kind === 'real' ? 'Real drones' : 'Gazebo'} · {run.dir}</p></div>
          <button className="chip" onClick={onClose}>Close</button>
        </header>
        {err && <div className="runs-err">{err}</div>}
        {!rep && !err && <div className="runs-empty">Reading the logs…</div>}
        {rep && !names.length && <div className="runs-empty">No drone was flying in this run.</div>}
        {rep && names.length > 0 && <>
          <div className="run-grid">
            <div className="run-3d">
              <div className="run-views">
                {[['iso', 0.65, 0.55], ['top', 0, 1.5], ['front', 0, 0.06], ['side', 1.5708, 0.06]].map(([k, yaw, pitch]) => <button key={k} className="chip" onClick={() => setView({ ...view, yaw, pitch })}>{k}</button>)}
                <span className="run-legend">solid = flown · dashed = planned</span>
              </div>
              <Paths rep={rep} view={view} setView={setView} cursor={cursor} />
            </div>
            <div className="run-side">
              <table className="run-table">
                <thead><tr><th>Drone</th><th>RMS xy</th><th>max xy</th><th>RMS z</th><th>RMS 3D</th><th>max 3D</th></tr></thead>
                <tbody>{names.map((d) => { const s = rep.drones[d].truth || rep.drones[d].estimate; return (
                  <tr key={d}><td><i className="dot" style={{ background: color(d) }} />{d}</td>
                    <td>{f1(s?.rms_xy_cm)}</td><td>{f1(s?.max_xy_cm)}</td><td>{f1(s?.rms_z_cm)}</td><td>{f1(s?.rms_3d_cm)}</td><td>{f1(s?.max_3d_cm)}</td></tr>) })}</tbody>
              </table>
              <p className="run-small">Errors in cm, from the planned path while following it or holding a spot (MISSION / STREAM / HOLD).
                {names.some((d) => rep.drones[d].truth) ? ' Gazebo ground truth.' : ' Drone position estimate (camera).'}</p>
              {rep.separation && <div className={`run-sep ${rep.separation.min_m < 0.15 ? 'bad' : ''}`}>
                Closest approach <b>{(rep.separation.min_m * 100).toFixed(1)} cm</b> ({rep.separation.pair.join(' – ')} at {rep.separation.t} s)</div>}
              {rep.events.length > 0 && <details className="run-events"><summary>Failsafe events ({rep.events.length})</summary>{rep.events.map((e, i) => <div key={i}>{e}</div>)}</details>}
            </div>
          </div>
          <ErrorPlot rep={rep} setCursor={setCursor} />
        </>}
      </div>
    </div>
  )
}

function Paths({ rep, view, setView, cursor }) {
  const ref = useRef(null)
  const viewRef = useRef(view); viewRef.current = view
  const box = useMemo(() => {
    let b = [Infinity, -Infinity, Infinity, -Infinity, 0]
    Object.values(rep.drones).forEach((d) => d.points.forEach((p) => { b = [Math.min(b[0], p[1], p[4]), Math.max(b[1], p[1], p[4]), Math.min(b[2], p[2], p[5]), Math.max(b[3], p[2], p[5]), Math.max(b[4], p[3], p[6])] }))
    return b
  }, [rep])

  useEffect(() => {
    const cv = ref.current, dpr = window.devicePixelRatio || 1
    const w = cv.clientWidth, h = cv.clientHeight
    cv.width = w * dpr; cv.height = h * dpr
    const g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, w, h)
    const [x0, x1, y0, y1, zm] = [box[0] - 0.2, box[1] + 0.2, box[2] - 0.2, box[3] + 0.2, Math.max(1, box[4] + 0.2)]
    const c = [(x0 + x1) / 2, (y0 + y1) / 2, zm * 0.4], span = Math.max(x1 - x0, y1 - y0, zm), D = 8
    const zoom = (Math.min(w, h) / (span * 1.05)) * view.zoom
    const cy = Math.cos(view.yaw), sy = Math.sin(view.yaw), cp = Math.cos(view.pitch), sp = Math.sin(view.pitch)
    const P = (x, y, z) => { const X = x - c[0], Y = y - c[1], Z = z - c[2]; const a = X * cy - Y * sy, b = X * sy + Y * cy; const k = (zoom * D) / (D + b * cp - Z * sp); return [w / 2 + a * k, h / 2 - (b * sp + Z * cp) * k] }
    const line = (pts, st, lw = 1, dash = []) => { g.beginPath(); pts.forEach((p, i) => (i ? g.lineTo(...p) : g.moveTo(...p))); g.strokeStyle = st; g.lineWidth = lw; g.setLineDash(dash); g.stroke(); g.setLineDash([]) }
    const fl = [[x0, y0], [x1, y0], [x1, y1], [x0, y1], [x0, y0]]
    g.beginPath(); fl.forEach(([x, y], i) => { const p = P(x, y, 0); i ? g.lineTo(...p) : g.moveTo(...p) }); g.fillStyle = '#1d1e21'; g.fill()
    for (let x = Math.ceil(x0 * 4) / 4; x <= x1; x += 0.25) line([P(x, y0, 0), P(x, y1, 0)], '#2a2c30')
    for (let y = Math.ceil(y0 * 4) / 4; y <= y1; y += 0.25) line([P(x0, y, 0), P(x1, y, 0)], '#2a2c30')
    line(fl.map(([x, y]) => P(x, y, 0)), '#4c4f55', 1.5)
    g.font = '11px "Manrope Variable", system-ui'; g.fillStyle = '#8c8f89'
    for (let z = 0.5; z <= zm; z += 0.5) { const p = P(x0, y0, z); g.fillText(`${z} m`, p[0] - 34, p[1] + 4); line([P(x0, y0, z - 0.5), p], '#36383d') }
    Object.entries(rep.drones).forEach(([d, v]) => {
      const col = color(d), pts = v.points
      g.globalAlpha = 0.25; line(pts.map((p) => P(p[1], p[2], 0)), col, 1); g.globalAlpha = 1
      g.globalAlpha = 0.85; line(pts.filter((p) => p[7]).map((p) => P(p[4], p[5], p[6])), col, 1.6, [6, 5]); g.globalAlpha = 1
      line(pts.map((p) => P(p[1], p[2], p[3])), col, 2.4)
      const q = cursor == null ? pts[pts.length - 1] : pts.reduce((a, b) => (Math.abs(b[0] - cursor) < Math.abs(a[0] - cursor) ? b : a), pts[0])
      const s = P(q[1], q[2], q[3])
      g.beginPath(); g.arc(s[0], s[1], 8, 0, 7); g.fillStyle = col; g.fill()
      g.fillStyle = '#141516'; g.font = '800 10px system-ui'; g.textAlign = 'center'; g.fillText(d.slice(5), s[0], s[1] + 3.5); g.textAlign = 'left'
      if (cursor != null && q[7]) { const r = P(q[4], q[5], q[6]); line([s, r], '#f0604f', 1.2); g.beginPath(); g.arc(r[0], r[1], 3, 0, 7); g.strokeStyle = col; g.stroke() }
    })
  })

  useEffect(() => {
    const cv = ref.current; let last = null
    const down = (e) => { cv.setPointerCapture(e.pointerId); last = [e.clientX, e.clientY] }
    const move = (e) => { if (!last) return; const v = viewRef.current; setView({ ...v, yaw: v.yaw + (e.clientX - last[0]) * 0.008, pitch: Math.max(0.04, Math.min(1.52, v.pitch + (e.clientY - last[1]) * 0.006)) }); last = [e.clientX, e.clientY] }
    const up = () => { last = null }
    const wheel = (e) => { e.preventDefault(); const v = viewRef.current; setView({ ...v, zoom: Math.max(0.4, Math.min(5, v.zoom * Math.exp(-e.deltaY * 0.0012))) }) }
    cv.addEventListener('pointerdown', down); cv.addEventListener('pointermove', move); cv.addEventListener('pointerup', up); cv.addEventListener('wheel', wheel, { passive: false })
    return () => { cv.removeEventListener('pointerdown', down); cv.removeEventListener('pointermove', move); cv.removeEventListener('pointerup', up); cv.removeEventListener('wheel', wheel) }
  }, [setView])
  return <canvas ref={ref} className="run-canvas" aria-label="3D view of the run. Drag to rotate, scroll to zoom." />
}

function ErrorPlot({ rep, setCursor }) {
  const ref = useRef(null)
  const [mode, setMode] = useState('xy')
  const data = useMemo(() => Object.entries(rep.drones).map(([d, v]) => ({ d, pts: v.points.filter((p) => p[7]).map((p) => [p[0], mode === 'xy' ? Math.hypot(p[1] - p[4], p[2] - p[5]) * 100 : (p[3] - p[6]) * 100]) })), [rep, mode])
  const range = useMemo(() => {
    let t0 = Infinity, t1 = -Infinity, lo = mode === 'xy' ? 0 : -5, hi = 5
    data.forEach(({ pts }) => pts.forEach(([t, e]) => { t0 = Math.min(t0, t); t1 = Math.max(t1, t); lo = Math.min(lo, e); hi = Math.max(hi, e) }))
    return { t0, t1, lo, hi }
  }, [data, mode])
  const pad = { l: 44, r: 12, t: 10, b: 24 }
  useEffect(() => {
    const cv = ref.current, dpr = window.devicePixelRatio || 1, w = cv.clientWidth, h = cv.clientHeight
    cv.width = w * dpr; cv.height = h * dpr
    const g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, w, h)
    if (!isFinite(range.t0)) { g.fillStyle = '#a3a49e'; g.fillText('No samples while following the planned path.', 20, 30); return }
    const X = (t) => pad.l + ((t - range.t0) / Math.max(1e-6, range.t1 - range.t0)) * (w - pad.l - pad.r)
    const Y = (e) => h - pad.b - ((e - range.lo) / (range.hi - range.lo)) * (h - pad.t - pad.b)
    g.font = '11px "Manrope Variable", system-ui'; g.fillStyle = '#8c8f89'; g.strokeStyle = '#2a2c30'
    const step = range.hi - range.lo > 40 ? 10 : 5
    for (let e = Math.ceil(range.lo / step) * step; e <= range.hi; e += step) { g.beginPath(); g.moveTo(pad.l, Y(e)); g.lineTo(w - pad.r, Y(e)); g.stroke(); g.fillText(`${e}`, 8, Y(e) + 4) }
    const ts = Math.max(1, Math.round((range.t1 - range.t0) / 8))
    for (let t = Math.ceil(range.t0 / ts) * ts; t <= range.t1; t += ts) g.fillText(`${t}s`, X(t) - 8, h - 6)
    data.forEach(({ d, pts }) => {
      g.beginPath(); let prev = null
      pts.forEach(([t, e]) => { (prev != null && t - prev > 1) || prev == null ? g.moveTo(X(t), Y(e)) : g.lineTo(X(t), Y(e)); prev = t })
      g.strokeStyle = color(d); g.lineWidth = 1.6; g.stroke()
    })
  })
  const onMove = (e) => {
    const r = ref.current.getBoundingClientRect(), x = e.clientX - r.left
    if (!isFinite(range.t0)) return
    setCursor(range.t0 + ((x - pad.l) / (r.width - pad.l - pad.r)) * (range.t1 - range.t0))
  }
  return (
    <div className="run-plot">
      <div className="run-views">
        <b>Error from the planned path (cm)</b>
        <button className={`chip ${mode === 'xy' ? 'on' : ''}`} onClick={() => setMode('xy')}>horizontal</button>
        <button className={`chip ${mode === 'z' ? 'on' : ''}`} onClick={() => setMode('z')}>height</button>
        <span className="run-legend">hover to see the drones at that time in 3D</span>
      </div>
      <canvas ref={ref} className="run-err-canvas" onMouseMove={onMove} onMouseLeave={() => setCursor(null)} />
    </div>
  )
}
