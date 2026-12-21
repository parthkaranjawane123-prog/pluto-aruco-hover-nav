import { useState } from 'react'
import DroneCard from '../components/DroneCard.jsx'
import FleetDialog from '../components/FleetDialog.jsx'
import { ConfirmDialog, HoldButton } from '../components/Safety.jsx'
import { sendCommand } from '../services/api.js'

const f2 = (v) => (v == null ? '–' : v.toFixed(2))

function DroneControls({ d, source, session, enabled, linked }) {
  const [busy, setBusy] = useState('')
  const [err, setErr] = useState('')
  const [ask, setAsk] = useState(false)
  const role = session.user.role
  const allowed = role === 'admin' || role === 'operator'
  const can = allowed && enabled && linked
  const send = async (action, extra = {}) => {
    setBusy(action); setErr('')
    try { await sendCommand(session.token, { source, action, scope: String(d.id), ...extra }); return true }
    catch (e) { setErr(e.message); return false } finally { setBusy('') }
  }
  const p = d.pose, t = d.target
  return (
    <div className="dctl">
      <table className="pose-t">
        <thead><tr><th scope="col"><span className="sr">Axis</span></th><th scope="col">Now</th><th scope="col">Target</th></tr></thead>
        <tbody>
          <tr><th scope="row">x</th><td>{f2(p?.x)}</td><td>{f2(t?.x)}</td></tr>
          <tr><th scope="row">y</th><td>{f2(p?.y)}</td><td>{f2(t?.y)}</td></tr>
          <tr><th scope="row">z</th><td>{f2(p?.z)}</td><td>{f2(t?.z)}</td></tr>
          <tr><th scope="row">yaw</th><td>{p?.yaw == null ? '–' : `${Math.round(((p.yaw % 360) + 360) % 360)}°`}</td><td /></tr>
        </tbody>
      </table>
      <div className="dctl-btns">
        <button className="cmd sm" disabled={!can || !d.flying || !!busy} onClick={() => send('hover')}>Hover</button>
        <button className="cmd sm warn" disabled={!allowed || busy === 'land'} onClick={() => send('land')}>Land</button>
        <HoldButton className="cmd sm danger" disabled={!can || !!busy} onHeld={() => setAsk(true)} label={`Cut motors on ${d.name}, hold for 1.5 seconds`}>Cutoff</HoldButton>
      </div>
      {err && <p className="tone-err dctl-err" role="alert">{err}</p>}
      {ask && (
        <ConfirmDialog title={`Cut the motors on ${d.name}?`} confirmLabel="Cut motors now" busy={busy === 'cutoff'} error={err}
          onCancel={() => { setAsk(false); setErr('') }}
          onConfirm={async () => { if (await send('cutoff', { confirm: 'CUTOFF' })) setAsk(false) }}>
          <p>{d.name} stops its motors at once and <b>falls</b>{d.pose ? ` from ${d.pose.z.toFixed(2)} m` : ''}. The other drones keep flying.</p>
        </ConfirmDialog>
      )}
    </div>
  )
}

export default function DronesView({ snap, session, source, onFleet }) {
  const [fleet, setFleet] = useState(false)
  const enabled = !!snap.commands_enabled
  const linked = !!snap.bridge?.connected
  return (
    <div className="page drones">
      {(!enabled || !linked) && (
        <p className="notice">{!enabled ? 'Commands to the real drones are switched off in fleet.yaml ( gcs.commands.enabled ). Status and poses still show.' : `Not connected to ${{ sim: 'the simulator', gazebo: 'Gazebo', real: 'the drones' }[source]}: buttons are off.`}</p>
      )}
      <div className="fleet-bar">
        <button className="btn sm" disabled={session.user.role === 'observer'} onClick={() => setFleet(true)}>Manage fleet</button>
        <span className="muted">Add or remove real drones, change or reset their tags.</span>
      </div>
      {fleet && <FleetDialog token={session.token} onSaved={onFleet} onClose={() => setFleet(false)} />}
      <div className="drone-grid">
        {snap.drones.map((d) => (
          <div key={d.id} className="drone-cell">
            <DroneCard d={d} />
            <DroneControls d={d} source={source} session={session} enabled={enabled} linked={linked} />
          </div>
        ))}
      </div>
    </div>
  )
}
