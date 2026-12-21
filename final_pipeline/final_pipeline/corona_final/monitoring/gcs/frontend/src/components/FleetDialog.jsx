import { useEffect, useState } from 'react'
import { cameraStart, getFleet, saveFleet } from '../services/api.js'

export default function FleetDialog({ token, onSaved, onClose }) {
  const [rows, setRows] = useState(null)
  const [blocked, setBlocked] = useState('')
  const [busy, setBusy] = useState('')
  const [err, setErr] = useState('')
  const [bad, setBad] = useState({})
  const [done, setDone] = useState(null)
  const [cam, setCam] = useState('')

  useEffect(() => {
    getFleet(token).then((r) => {
      setRows(r.drones.map((d) => ({ ...d, key: d.id, tag: d.tag_id == null ? '' : String(d.tag_id) })))
      setBlocked(r.busy)
    }).catch((e) => setErr(e.message))
  }, [token])
  useEffect(() => {
    const k = (e) => { if (e.key === 'Escape' && !busy) onClose() }
    window.addEventListener('keydown', k)
    return () => window.removeEventListener('keydown', k)
  }, [onClose, busy])

  const edit = (fn) => { setRows(fn); setBad({}); setErr('') }
  const set = (key, v) => edit((rs) => rs.map((r) => (r.key === key ? { ...r, ...v } : r)))
  const save = async () => {
    const wrong = {}
    rows.forEach((r, i) => { if (r.tag.trim() && !/^\d+$/.test(r.tag.trim())) wrong[i] = 'A tag is a whole number, or empty.' })
    if (Object.keys(wrong).length) { setBad(wrong); return }
    setBusy('save'); setErr(''); setBad({})
    try {
      const r = await saveFleet(token, rows.map((x) => ({ id: x.id ?? null, ip: x.ip, tag_id: x.tag.trim() ? Number(x.tag) : null })))
      setDone(r); onSaved?.()
    } catch (e) { setErr(e.message); setBad(e.fields || {}) } finally { setBusy('') }
  }
  const restartCam = async () => {
    setBusy('cam'); setErr('')
    try { await cameraStart(token, true); setCam('Camera restarted.') } catch (e) { setErr(e.message) } finally { setBusy('') }
  }

  return (
    <div className="modal-bg">
      <div className="modal fleet-modal" role="dialog" aria-modal="true" aria-label="Manage fleet">
        <h2>Manage fleet</h2>
        {done ? (
          <>
            <p>Saved: {done.drones.length} drone{done.drones.length === 1 ? '' : 's'} in the fleet.</p>
            {done.tags_changed && (done.camera_follows_fleet
              ? <p>The camera uses the new tags after a restart. {cam || <button className="btn sm" disabled={!!busy} onClick={restartCam}>{busy === 'cam' ? 'Restarting…' : 'Restart camera'}</button>}</p>
              : <p className="tone-warn">The camera script on this computer is missing or has its own fixed tag list, so the new tags do not reach tag detection. Install the updated start_camera_elq.sh before flying.</p>)}
          </>
        ) : (
          <>
            <p className="muted">Real drones only. Press Reset tag to clear a tag, then type a new one or leave it empty.</p>
            {blocked && <p className="tone-warn">Cannot save now: {blocked}.</p>}
            <div className="fleet-rows">
              {(rows || []).map((r, i) => (
                <div key={r.key} className="fleet-row" style={{ '--c': r.color }}>
                  <i /><b>{r.name}</b>
                  <input aria-label={`${r.name} IP`} placeholder="192.168.0.…" value={r.ip} onChange={(e) => set(r.key, { ip: e.target.value })} />
                  <input aria-label={`${r.name} tag`} placeholder="No tag" inputMode="numeric" value={r.tag} onChange={(e) => set(r.key, { tag: e.target.value })} />
                  <button className="btn ghost sm" disabled={!r.tag} onClick={() => set(r.key, { tag: '' })}>Reset tag</button>
                  <button className="btn ghost sm" disabled={rows.length < 2} aria-label={`Remove ${r.name}`} onClick={() => edit((rs) => rs.filter((x) => x.key !== r.key))}>Remove</button>
                  {bad[i] && <small className="err" role="alert">{bad[i]}</small>}
                </div>
              ))}
            </div>
            <div className="fleet-tools">
              <button className="btn ghost sm" disabled={!rows} onClick={() => edit((rs) => [...rs, { key: `new${Date.now()}`, name: 'New drone', ip: '', tag: '' }])}>Add drone</button>
              <button className="btn ghost sm" disabled={!rows} onClick={() => edit((rs) => rs.map((r) => ({ ...r, tag: '' })))}>Reset all tags</button>
            </div>
          </>
        )}
        {err && <p className="errbox" role="alert">{err}</p>}
        <div className="modal-actions">
          <button className="btn ghost" onClick={onClose} disabled={!!busy} autoFocus>{done ? 'Close' : 'Cancel'}</button>
          {!done && <button className="btn primary" onClick={save} disabled={!rows || !!busy}>{busy === 'save' ? 'Saving…' : 'Save fleet'}</button>}
        </div>
      </div>
    </div>
  )
}
