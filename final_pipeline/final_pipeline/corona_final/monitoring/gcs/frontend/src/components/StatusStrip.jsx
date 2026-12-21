import { useEffect, useState } from 'react'
import RouterWidget from './RouterIcon.jsx'
import { ConfirmDialog, HoldButton } from './Safety.jsx'
import { IconStop } from './icons.jsx'
import { sendCommand } from '../services/api.js'

const TITLE = { live: 'Live flight', sim: 'Simulation', drones: 'Drones', plan: 'Planned trajectory', net: 'Network' }
const MSTATE = { running: 'ok', takeoff: 'ok', transit: 'ok', hover: 'warn', landing: 'warn', idle: 'mute', complete: 'mute', replanning: 'warn', aborted: 'err' }

function Clock() {
  const [t, setT] = useState(new Date())
  useEffect(() => { const i = setInterval(() => setT(new Date()), 1000); return () => clearInterval(i) }, [])
  return <time className="strip-clock">{t.toLocaleTimeString([], { hour12: false })}</time>
}

function StripEstop({ source, snap, session }) {
  const [ask, setAsk] = useState(false)
  const [busy, setBusy] = useState(false)
  const [err, setErr] = useState('')
  const role = session.user.role
  const can = (role === 'admin' || role === 'operator') && !!snap?.bridge?.connected && !!snap?.commands_enabled
  const send = async () => {
    setBusy(true); setErr('')
    try { await sendCommand(session.token, { source, action: 'cutoff', scope: 'all', confirm: 'CUTOFF' }); setAsk(false) }
    catch (e) { setErr(e.message) } finally { setBusy(false) }
  }
  return (
    <>
      <HoldButton className="estop" disabled={!can} onHeld={() => setAsk(true)} label={`Emergency stop, ${{ sim: 'built-in simulation', gazebo: 'Gazebo', real: 'real drones' }[source]}: hold 1.5 seconds`}>
        <IconStop width={17} height={17} /> E-STOP{source === 'sim' ? ' (sim)' : source === 'gazebo' ? ' (Gazebo)' : ''}
      </HoldButton>
      {ask && (
        <ConfirmDialog title={`Emergency stop ${source === 'real' ? 'all drones' : 'the simulation'}?`} confirmLabel="Cut motors now" busy={busy} error={err}
          onCancel={() => { setAsk(false); setErr('') }} onConfirm={send}>
          <p>Every {source === 'real' ? '' : 'simulated '}drone stops its motors at once and <b>falls</b>.</p>
          {source === 'real' && <p>A drone that has lost its link will not get this: keep the physical procedure ready.</p>}
        </ConfirmDialog>
      )}
    </>
  )
}

const SRC_LABEL = { real: 'Real drones', sim: 'Built-in', gazebo: 'Gazebo' }

export default function StatusStrip({ tab, source, fleet, setFleet, engine, setEngine, snap, cfg, conn, session }) {
  const bridge = snap?.bridge
  const m = snap?.mission
  const act = m?.active_drones?.length ?? 0
  const all = m?.configured_drones?.length ?? snap?.drones?.length ?? 0
  return (
    <header className="strip">
      <div className="strip-where">
        <h1>{TITLE[tab]}</h1>
        {fleet && (
          <div className="seg2 small" role="group" aria-label="Fleet shown">
            {['real', 'sim', 'gazebo'].map((k) => (
              <button key={k} aria-pressed={fleet === k} className={fleet === k ? 'on' : ''} onClick={() => setFleet(k)}>{SRC_LABEL[k]}</button>
            ))}
          </div>
        )}
        {engine && (
          <div className="seg2 small" role="group" aria-label="Simulator">
            {[['sim', 'Built-in'], ['gazebo', 'Gazebo']].map(([k, l]) => (
              <button key={k} aria-pressed={engine === k} className={engine === k ? 'on' : ''} onClick={() => setEngine(k)}>{l}</button>
            ))}
          </div>
        )}
        {m && m.kind !== 'none' && (
          <span className={`strip-mission tone-${MSTATE[m.state] || 'mute'}`}>
            <i className="led" />{m.name}<em>{m.state}</em><b>{act}/{all}</b>
          </span>
        )}
      </div>
      <div className="strip-right">
        <span className={`conn tone-${conn === 'open' ? 'ok' : 'err'}`} title="Browser to backend link">
          <i className="led" />{conn === 'open' ? 'Backend' : conn === 'connecting' ? 'Connecting…' : 'Reconnecting…'}
        </span>
        <span className={`conn tone-${bridge?.connected ? 'ok' : 'err'}`} title={{ sim: 'Backend to the built-in simulator', gazebo: 'Backend to Gazebo ( ROS 2 bridge )', real: 'Backend to the drones ( ROS 2 bridge )' }[source]}>
          <i className="led" />{{ sim: ['Simulator', 'Simulator off'], gazebo: ['Gazebo', 'Gazebo not connected'], real: ['Drones', 'Drones not connected'] }[source][bridge?.connected ? 0 : 1]}
        </span>
        {source === 'real' && <RouterWidget snap={snap} cfg={cfg} />}
        <StripEstop source={source} snap={snap} session={session} />
        <Clock />
      </div>
    </header>
  )
}
