import { useEffect, useRef, useState } from 'react'

export function HoldButton({ ms = 1500, onHeld, disabled, className = '', children, label }) {
  const [p, setP] = useState(0)
  const raf = useRef(0)
  const t0 = useRef(0)
  const fired = useRef(false)

  const stop = () => { cancelAnimationFrame(raf.current); t0.current = 0; setP(0) }
  const begin = () => {
    if (disabled || t0.current) return
    fired.current = false
    t0.current = performance.now()
    const tick = (now) => {
      const k = Math.min(1, (now - t0.current) / ms)
      setP(k)
      if (k >= 1) { fired.current = true; stop(); onHeld?.() } else raf.current = requestAnimationFrame(tick)
    }
    raf.current = requestAnimationFrame(tick)
  }
  useEffect(() => () => cancelAnimationFrame(raf.current), [])

  return (
    <button type="button" className={`hold ${className} ${p > 0 ? 'holding' : ''}`} disabled={disabled} aria-label={label}
      onPointerDown={(e) => { e.currentTarget.setPointerCapture?.(e.pointerId); begin() }}
      onPointerUp={stop} onPointerCancel={stop} onPointerLeave={stop}
      onKeyDown={(e) => { if ((e.key === ' ' || e.key === 'Enter') && !e.repeat) { e.preventDefault(); begin() } }}
      onKeyUp={(e) => { if (e.key === ' ' || e.key === 'Enter') stop() }}
      onContextMenu={(e) => e.preventDefault()}
      style={{ '--p': p }}>
      <span className="hold-fill" aria-hidden="true" />
      <span className="hold-label">{children}</span>
      <span className="hold-hint" aria-hidden="true">{p > 0 ? 'Keep holding…' : 'Hold 1.5 s'}</span>
    </button>
  )
}

export function ConfirmDialog({ title, children, confirmLabel, danger = true, busy, error, onConfirm, onCancel }) {
  useEffect(() => {
    const k = (e) => { if (e.key === 'Escape') onCancel() }
    window.addEventListener('keydown', k)
    return () => window.removeEventListener('keydown', k)
  }, [onCancel])
  return (
    <div className="modal-bg" onMouseDown={(e) => e.target === e.currentTarget && onCancel()}>
      <div className={`modal ${danger ? 'danger' : ''}`} role="dialog" aria-modal="true" aria-label={title}>
        <h2>{title}</h2>
        {children}
        {error && <p className="errbox" role="alert">{error}</p>}
        <div className="modal-actions">
          <button className="btn ghost" onClick={onCancel} autoFocus>Cancel</button>
          <button className={`btn ${danger ? 'danger' : 'primary'}`} onClick={onConfirm} disabled={busy}>{busy ? 'Sending…' : confirmLabel}</button>
        </div>
      </div>
    </div>
  )
}
