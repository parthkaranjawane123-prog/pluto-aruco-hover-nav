import { useCallback, useEffect, useState } from 'react'
import { getMaint, maintCalibrate, maintFlash, uploadFirmware } from '../services/api.js'

const TITLES = { flash: 'Flash firmware', acc: 'Calibrate accelerometer', gyro: 'Calibrate gyro' }
const HOWTO = {
  flash: 'Props off, drones on the ground and powered. Each drone is backed up in full, then written and verified, one after another ( about 1 min each ). Its settings and calibration are kept. Unplug each battery once afterwards.',
  acc: 'Put the drone on a flat, level surface and do not touch it for 5 s.',
  gyro: 'Put the drone down and keep it completely still for 6 s.',
}

export default function MaintenanceBar({ session, allowed }) {
  const [open, setOpen] = useState(null)
  return (
    <div className="maint">
      <span className="maint-l">Drone setup</span>
      <div className="maint-row">
        {['flash', 'acc', 'gyro'].map((k) => (
          <button key={k} className="btn ghost sm" disabled={!allowed} onClick={() => setOpen(k)}>
            {{ flash: 'Flash firmware', acc: 'Accelerometer', gyro: 'Gyro' }[k]}
          </button>
        ))}
      </div>
      {open && <MaintDialog kind={open} token={session.token} onClose={() => setOpen(null)} />}
    </div>
  )
}

function MaintDialog({ kind, token, onClose }) {
  const [info, setInfo] = useState(null)
  const [scanning, setScanning] = useState(true)
  const [pick, setPick] = useState([])
  const [err, setErr] = useState('')
  const [sent, setSent] = useState(false)
  const [file, setFile] = useState(null)
  const [uploading, setUploading] = useState(false)
  const job = info?.job
  const mine = job && job.kind === kind
  const running = !!job?.running

  const scan = useCallback(async () => {
    setScanning(true); setErr('')
    try {
      const r = await getMaint(token, true)
      setInfo(r)
      const ready = r.drones.filter((d) => d.ready).map((d) => d.id)
      setPick(kind === 'flash' ? ready : ready.slice(0, 1))
    } catch (e) { setErr(e.message) } finally { setScanning(false) }
  }, [token, kind])
  useEffect(() => { scan() }, [scan])

  useEffect(() => {
    if (!sent && !running) return undefined
    const t = setInterval(async () => { try { const r = await getMaint(token, false); setInfo((o) => ({ ...o, ...r })) } catch {  } }, 1000)
    return () => clearInterval(t)
  }, [sent, running, token])

  useEffect(() => {
    const k = (e) => { if (e.key === 'Escape' && !running) onClose() }
    window.addEventListener('keydown', k)
    return () => window.removeEventListener('keydown', k)
  }, [onClose, running])

  const go = async () => {
    setErr('')
    try {
      const r = kind === 'flash' ? await maintFlash(token, pick, file?.id || null) : await maintCalibrate(token, pick[0], kind)
      setInfo((o) => ({ ...o, job: r })); setSent(true)
    } catch (e) { setErr(e.message) }
  }
  const toggle = (id) => setPick((p) => (kind === 'flash' ? (p.includes(id) ? p.filter((x) => x !== id) : [...p, id]) : [id]))
  const fw = file || info?.firmware
  const choose = async (e) => {
    const f = e.target.files?.[0]
    if (!f) return
    setUploading(true); setErr('')
    try { setFile(await uploadFirmware(token, f)) } catch (x) { setErr(`${f.name}: ${x.message}`) } finally { setUploading(false); e.target.value = '' }
  }
  const n = pick.length
  const canGo = !uploading && !scanning && !running && !sent && n > 0 && (kind !== 'flash' || fw?.ok)

  return (
    <div className="modal-bg" onMouseDown={(e) => e.target === e.currentTarget && !running && onClose()}>
      <div className={`modal maint-modal ${kind === 'flash' ? 'danger' : ''}`} role="dialog" aria-modal="true" aria-label={TITLES[kind]}>
        <h2>{TITLES[kind]}</h2>
        {kind === 'flash' && fw && (
          <p className="maint-fw">{fw.ok ? <>Image <b className="mono">{fw.name}</b> <span className="mono muted">sha {fw.sha256} · {Math.round(fw.size / 1024)} KB</span></> : <span className="tone-err">{fw.detail}</span>}</p>
        )}
        {kind === 'flash' && !sent && (
          <div className="fw-pick">
            <label className={`btn sm ${running || uploading ? 'off' : ''}`}>{uploading ? 'Checking…' : 'Choose file…'}
              <input type="file" accept=".bin,.hex" disabled={running || uploading} onChange={choose} /></label>
            {file ? <button className="btn ghost sm" disabled={running || uploading} onClick={() => setFile(null)}>Use default</button> : <span className="muted">Default image; choose a .bin or .hex to change it</span>}
          </div>
        )}
        {kind === 'flash' && file && !sent && <p className="tone-warn">The file is only checked to be an STM32F303 image. Make sure it is for this board and matches the flight scripts.</p>}
        <p className="muted">{HOWTO[kind]}</p>

        {!sent && (
          <>
            <div className="maint-h"><span>{kind === 'flash' ? 'Drones' : 'Select the drone'}</span>
              <button className="btn ghost sm" onClick={scan} disabled={scanning || running}>{scanning ? 'Looking…' : 'Look again'}</button></div>
            <ul className="maint-list" role={kind === 'flash' ? 'group' : 'radiogroup'}>
              {(info?.drones || []).map((d) => (
                <li key={d.id} className={d.ready ? '' : 'off'}>
                  <label>
                    <input type={kind === 'flash' ? 'checkbox' : 'radio'} name="maint-drone" disabled={!d.ready || running}
                      checked={pick.includes(d.id)} onChange={() => toggle(d.id)} />
                    <i style={{ '--c': d.color }} /><b>{d.name}</b><span className="mono muted">{d.ip}</span>
                    <span className={`maint-st tone-${d.ready ? 'ok' : d.visible ? 'warn' : 'mute'}`}>{d.ready ? 'Ready' : d.detail}</span>
                  </label>
                </li>
              ))}
              {scanning && !info && <li className="muted">Looking for drones…</li>}
            </ul>
          </>
        )}

        {(sent || (running && !mine)) && job && (
          <>
            {running && !mine && !sent && <p className="tone-warn">A {job.kind === 'flash' ? 'firmware flash' : 'calibration'} is running.</p>}
            <ul className="maint-list steps">
              {job.steps.map((s) => (
                <li key={s.drone}><b>{s.drone}</b><span className={`maint-st tone-${s.status === 'ok' ? 'ok' : s.status === 'failed' ? 'err' : s.status === 'running' ? 'warn' : 'mute'}`}>{{ ok: 'Done', failed: 'Failed', running: 'Running', waiting: 'Waiting' }[s.status]}</span>
                  <small className="mono">{s.text}</small></li>
              ))}
            </ul>
            {!running && job.result && <p className="muted">Finished: {job.result}.</p>}
          </>
        )}

        {err && <p className="errbox" role="alert">{err}</p>}
        <div className="modal-actions">
          <button className="btn ghost" onClick={onClose} disabled={running} autoFocus>{sent && !running ? 'Close' : 'Cancel'}</button>
          {!sent && (
            <button className={`btn ${kind === 'flash' ? 'danger' : 'primary'}`} onClick={go} disabled={!canGo}>
              {kind === 'flash' ? `Flash ${n} drone${n === 1 ? '' : 's'}` : 'Calibrate'}
            </button>
          )}
        </div>
      </div>
    </div>
  )
}
