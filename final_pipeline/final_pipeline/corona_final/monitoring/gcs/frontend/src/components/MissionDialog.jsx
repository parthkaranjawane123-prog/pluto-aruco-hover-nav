import { useEffect, useState } from 'react'
import { saveMissionDefault } from '../services/api.js'
import { checkMission, rangesFor } from '../services/missionRules.js'

const FIELDS = {
  spacing_m: { label: 'Spacing', unit: 'm', step: 0.01, help: 'Between neighbouring drones' },
  radius_m: { label: 'Radius', unit: 'm', step: 0.01, help: 'Of the circle' },
  speed_mps: { label: 'Speed', unit: 'm/s', step: 0.05, help: 'Flight speed' },
  height_m: { label: 'Height', unit: 'm', step: 0.05, help: 'Centre of the wave' },
  amplitude_m: { label: 'Wave amplitude', unit: 'm', step: 0.01, help: 'Up and down from the height' },
  period_s: { label: 'Wave period', unit: 's', step: 0.5, help: 'One full wave' },
}

function Field({ k, value, onChange, error }) {
  const f = FIELDS[k]
  const id = `md-${k}`
  return (
    <div className={`field ${error ? 'bad' : ''}`}>
      <label htmlFor={id}>{f.label}</label>
      <div className="field-in">
        <input id={id} type="number" inputMode="decimal" step={f.step} value={Number.isFinite(value) ? value : ''}
          onChange={(e) => onChange(k, e.target.value === '' ? NaN : Number(e.target.value))}
          aria-invalid={!!error} aria-describedby={`${id}-m`} />
        <span>{f.unit}</span>
      </div>
      <small id={`${id}-m`} className={error ? 'err' : ''}>{error || f.help}</small>
    </div>
  )
}

function Preview({ cfg, arena, drones, bad }) {
  const { x_min, x_max, y_min, y_max } = arena
  const S = 100, pad = 18
  const W = (x_max - x_min) * S, H = (y_max - y_min) * S
  const sx = (x) => (x - x_min) * S, sy = (y) => (y_max - y) * S
  const n = Math.max(1, cfg.drones || 1)
  const pts = Array.from({ length: n }, (_, i) => cfg.kind === 'line'
    ? [(i - (n - 1) / 2) * (cfg.spacing_m || 0), 0]
    : [(cfg.radius_m || 0) * Math.cos((2 * Math.PI * i) / n), (cfg.radius_m || 0) * Math.sin((2 * Math.PI * i) / n)])
  const known = drones.slice().sort((a, b) => a.id - b.id)
  const fly = Array.from({ length: n }, (_, i) => known[i] || { id: i + 1 })
  return (
    <svg className={`md-preview ${bad ? 'bad' : ''}`} viewBox={`${-pad} ${-pad} ${W + 2 * pad} ${H + 2 * pad}`} role="img"
      aria-label={`Preview: ${n} drones in a ${cfg.kind}`}>
      <rect x="0" y="0" width={W} height={H} rx="10" className="pv-floor" />
      <line x1={sx(0)} x2={sx(0)} y1="0" y2={H} className="pv-axis" /><line y1={sy(0)} y2={sy(0)} x1="0" x2={W} className="pv-axis" />
      {cfg.kind === 'circle' && cfg.radius_m > 0 && <circle cx={sx(0)} cy={sy(0)} r={cfg.radius_m * S} className="pv-ring" />}
      {cfg.kind === 'line' && n > 1 && <line x1={sx(pts[0][0])} x2={sx(pts[n - 1][0])} y1={sy(0)} y2={sy(0)} className="pv-ring" />}
      {pts.map(([x, y], i) => (
        <g key={i} transform={`translate(${sx(x)},${sy(y)})`} style={{ '--c': fly[i]?.color || '#a6d47e' }}>
          <circle r="13" className="pv-dot" /><text y="4.5" textAnchor="middle" className="pv-id">{fly[i]?.id}</text>
        </g>
      ))}
      {cfg.kind === 'line' && n > 1 && (
        <text x={(sx(pts[0][0]) + sx(pts[1][0])) / 2} y={sy(0) - 22} textAnchor="middle" className="pv-dim">{Math.round(cfg.spacing_m * 100)} cm</text>
      )}
      {cfg.kind === 'circle' && <text x={sx(0)} y={sy(0) + 5} textAnchor="middle" className="pv-dim">r {cfg.radius_m?.toFixed(2)} m</text>}
    </svg>
  )
}

export default function MissionDialog({ mission, arena, drones, source, role, token, busy, error, serverErrors = {}, onStart, onCancel }) {
  const { cfg, setCfg, def, setDef, geo, totals } = mission
  const [msg, setMsg] = useState('')
  const [saving, setSaving] = useState(false)
  useEffect(() => {
    const k = (e) => { if (e.key === 'Escape') onCancel() }
    window.addEventListener('keydown', k)
    return () => window.removeEventListener('keydown', k)
  }, [onCancel])
  useEffect(() => {
    if (cfg && totals && cfg.drones > totals[source]) setCfg({ ...cfg, drones: totals[source] })
  }, [cfg, totals, source, setCfg])
  if (!cfg || !geo || !totals) return null

  const total = totals[source]
  const errs = { ...checkMission(cfg, geo, total), ...serverErrors }
  const ok = Object.keys(errs).length === 0
  const set = (k, v) => { setCfg({ ...cfg, [k]: v }); setMsg('') }
  const n = cfg.drones
  const r = rangesFor(Math.max(1, Math.min(total, n || 1)), geo)
  const canEdit = role === 'admin' || role === 'operator'
  const isDefault = def && Object.keys(def).every((k) => def[k] === cfg[k])
  const k1 = cfg.kind === 'line' ? 'spacing_m' : 'radius_m'
  const lo = Math.max(r.heightMin, cfg.height_m - cfg.amplitude_m), hi = cfg.height_m + cfg.amplitude_m

  const save = async () => {
    setSaving(true); setMsg('')
    try { const res = await saveMissionDefault(token, cfg); setDef(res.default); setMsg('Saved as the default.') }
    catch (e) { setMsg(e.message) } finally { setSaving(false) }
  }

  return (
    <div className="modal-bg" onMouseDown={(e) => e.target === e.currentTarget && onCancel()}>
      <form className="modal mission-modal" role="dialog" aria-modal="true" aria-label="Mission settings"
        onSubmit={(e) => { e.preventDefault(); if (ok) onStart({ ...cfg, sep_guard: (source === 'gazebo' || source === 'real') && cfg.sep_guard === true }) }}>
        <header className="md-head">
          <div className="seg2 md-kind" role="group" aria-label="Formation">
            {[['line', 'Line'], ['circle', 'Circle']].map(([k, l]) => (
              <button type="button" key={k} aria-pressed={cfg.kind === k} className={cfg.kind === k ? 'on' : ''} onClick={() => set('kind', k)}>{l}</button>
            ))}
          </div>
          <h2>Start configuration</h2>
        </header>

        <div className="md-body">
          <div className="md-form">
            <div className={`field stepper ${errs.drones ? 'bad' : ''}`}>
              <label id="md-n">Drones</label>
              <div className="step" role="group" aria-labelledby="md-n">
                <button type="button" aria-label="One drone fewer" onClick={() => set('drones', Math.max(1, Math.min(total, (n || 1) - 1)))} disabled={n <= 1}>−</button>
                <output aria-live="polite">{n}</output>
                <button type="button" aria-label="One drone more" onClick={() => set('drones', Math.min(total, (n || 0) + 1))} disabled={n >= total}>+</button>
              </div>
              <small className={errs.drones ? 'err' : ''}>{errs.drones || `1 to ${total}; Pluto 1${n > 1 ? ` to ${n}` : ''} fly`}</small>
            </div>
            <Field k={k1} value={cfg[k1]} onChange={set} error={errs[k1]} />
            <Field k="speed_mps" value={cfg.speed_mps} onChange={set} error={errs.speed_mps} />
            <Field k="height_m" value={cfg.height_m} onChange={set} error={errs.height_m} />
            <Field k="amplitude_m" value={cfg.amplitude_m} onChange={set} error={errs.amplitude_m} />
            <Field k="period_s" value={cfg.period_s} onChange={set} error={errs.period_s} />
            {cfg.kind === 'circle' && cfg.radius_m > 0 && cfg.speed_mps > 0 && cfg.period_s > 0 && <small>
              Shared closed path: {Math.max(1, Math.round(2 * Math.PI * cfg.radius_m / cfg.speed_mps / cfg.period_s))} crests per lap;
              actual wave period {(2 * Math.PI * cfg.radius_m / cfg.speed_mps / Math.max(1, Math.round(2 * Math.PI * cfg.radius_m / cfg.speed_mps / cfg.period_s))).toFixed(3)} s.
              The nearest whole crest count keeps every drone on the same repeating path.
            </small>}
            {(source === 'gazebo' || source === 'real') && <label className={`md-toggle ${cfg.sep_guard === true ? 'on' : ''}`}>
              <span>Failsafe: minimum inter-drone distance</span>
              <input type="checkbox" role="switch" checked={cfg.sep_guard === true} onChange={(e) => set('sep_guard', e.target.checked)} />
              <i aria-hidden="true" />
            </label>}
          </div>
          <div className="md-side">
            <Preview cfg={cfg} arena={arena} drones={drones} bad={!!errs[k1] || !!errs.drones} />
            <dl className="md-facts">
              <div><dt>{cfg.kind === 'line' ? 'Line length' : 'Neighbours'}</dt>
                <dd>{cfg.kind === 'line' ? `${((n - 1) * cfg.spacing_m || 0).toFixed(2)} m` : `${Math.round(2 * cfg.radius_m * Math.sin(Math.PI / Math.max(2, n)) * 100)} cm apart`}</dd></div>
              <div><dt>Wave</dt><dd>{Number.isFinite(lo) && Number.isFinite(hi) ? `${lo.toFixed(2)} to ${hi.toFixed(2)} m` : '–'}</dd></div>
              <div><dt>Minimum spacing</dt><dd>{Math.round(geo.min_spacing_m * 100)} cm</dd></div>
            </dl>
          </div>
        </div>

        {(error || msg) && <p className={error ? 'errbox' : 'md-msg'} role={error ? 'alert' : 'status'}>{error || msg}</p>}
        <footer className="md-foot">
          <button type="button" className="btn ghost sm" onClick={() => { setCfg(def); setMsg('') }} disabled={!def || isDefault}>Use saved default</button>
          <button type="button" className="btn ghost sm" onClick={save} disabled={!canEdit || saving || !ok || isDefault}>{saving ? 'Saving…' : 'Set as default'}</button>
          <span className="md-spacer" />
          <button type="button" className="btn ghost" onClick={onCancel}>Cancel</button>
          <button type="submit" className="btn primary md-go" disabled={!ok || busy}>{busy ? 'Starting…' : `Start with ${n} drone${n === 1 ? '' : 's'}`}</button>
        </footer>
      </form>
    </div>
  )
}
