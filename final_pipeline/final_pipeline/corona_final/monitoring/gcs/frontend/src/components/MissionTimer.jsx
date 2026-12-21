import { useEffect, useRef, useState } from 'react'

const fmt = (s) => {
  if (s == null || !Number.isFinite(s)) return '--:--'
  const t = Math.max(0, s), m = Math.floor(t / 60), sec = t - m * 60
  return `${String(m).padStart(2, '0')}:${sec.toFixed(1).padStart(4, '0')}`
}

export default function MissionTimer({ timer }) {
  const base = useRef({ t: timer, at: performance.now() })
  const [, tick] = useState(0)
  useEffect(() => { base.current = { t: timer, at: performance.now() } }, [timer])
  useEffect(() => { const id = setInterval(() => tick((n) => n + 1), 100); return () => clearInterval(id) }, [])

  const { t, at } = base.current
  if (!t || t.elapsed_s == null) return null
  const dt = t.running ? (performance.now() - at) / 1000 : 0
  const startsIn = t.starts_in_s != null ? t.starts_in_s - dt : null
  const waiting = startsIn != null && startsIn > 0
  const elapsed = waiting ? 0 : t.elapsed_s + (t.starts_in_s != null ? Math.max(0, dt - t.starts_in_s) : dt)
  const known = t.total_s != null
  const remaining = known ? Math.max(0, t.total_s - elapsed) : null
  const frac = known && t.total_s > 0 ? Math.min(1, elapsed / t.total_s) : null
  const tone = !t.running ? 'done' : known && remaining < 10 ? 'end' : 'run'

  return (
    <div className={`mtimer mtimer-${tone}`} role="timer" aria-live="off" aria-label="Mission timer">
      <span className="mtimer-k">{waiting ? 'Starts in' : !t.running ? 'Mission done' : known ? 'Time left' : 'Elapsed'}</span>
      <b>{waiting ? fmt(startsIn) : known ? fmt(remaining) : fmt(elapsed)}</b>
      {known && <span className="mtimer-sub">{fmt(elapsed)} / {fmt(t.total_s)}</span>}
      {frac != null && <i className="mtimer-bar"><i style={{ width: `${(frac * 100).toFixed(1)}%` }} /></i>}
    </div>
  )
}
