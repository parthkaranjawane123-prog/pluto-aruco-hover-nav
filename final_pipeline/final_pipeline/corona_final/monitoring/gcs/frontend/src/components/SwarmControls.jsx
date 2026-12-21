import { useCallback, useEffect, useState } from 'react'
import { connectDrones, disconnectDrones, getGazeboStatus, launchGazebo, restartSim, sendCommand, stopGazebo } from '../services/api.js'
import { ConfirmDialog, HoldButton } from './Safety.jsx'
import MissionDialog from './MissionDialog.jsx'
import MaintenanceBar from './MaintenanceBar.jsx'
import { IconHover, IconLand, IconLink, IconPlay, IconPower, IconRestart } from './icons.jsx'

const RUNNING = ['takeoff', 'transit', 'running']
const STATUS_WORD = { sent: 'sent', acknowledged: 'done', failed: 'failed', preparing: 'preparing' }

export default function SwarmControls({ source, snap, cfg: appCfg, session, mission }) {
  const [busy, setBusy] = useState('')
  const [err, setErr] = useState('')
  const [ask, setAsk] = useState(null)
  const [cutIds, setCutIds] = useState([])
  const [lowBatt, setLowBatt] = useState(null)
  const [fieldErrors, setFieldErrors] = useState({})
  const role = session.user.role
  const allowed = role === 'admin' || role === 'operator'
  const linked = !!snap?.bridge?.connected
  const enabled = !!snap?.commands_enabled
  const proc = snap?.process
  const state = snap?.mission?.state
  const flying = snap?.drones?.some((d) => d.flying)
  const canCommand = allowed && linked && enabled
  const canStart = allowed && enabled && (linked || source === 'gazebo')
  const m = mission.cfg
  const [gz, setGz] = useState(null)
  const detect = useCallback(async () => {
    if (source !== 'gazebo') return
    setGz({ checking: true })
    try { setGz(await getGazeboStatus(session.token)) } catch (e) { setGz({ detail: e.message }) }
  }, [source, session.token])
  useEffect(() => { detect() }, [detect])
  const preparing = source === 'gazebo' && (gz?.preparing || snap?.command?.status === 'preparing')
  useEffect(() => {
    if (!preparing) return undefined
    const t = setInterval(async () => { try { setGz(await getGazeboStatus(session.token)) } catch {  } }, 3000)
    return () => clearInterval(t)
  }, [preparing, session.token])
  const nFly = Math.min(m?.drones || 1, mission.totals?.[source] || m?.drones || 1)
  const gzRunning = !!gz?.running
  const gzSpawned = gz?.spawned || m?.drones || 4
  const gzFull = source !== 'gazebo' ? '' : gz?.checking ? '' : gzRunning
    ? `Gazebo running with ${gz.spawned} drone${gz.spawned === 1 ? '' : 's'}${gz.launched_by_gcs ? '' : ' ( started outside the GCS )'}.`
      + (gz.handler === false ? ' Its swarm controller has no /gcs/command handler: update pluto_swarm ( gcs_link.py ).' : '')
    : gz?.detail || ''
  const gzLine = source !== 'gazebo' ? '' : gz?.checking ? 'Looking for Gazebo…'
    : gz?.ros === false ? 'ROS 2 not found on this computer: run the GCS on the Ubuntu laptop.'
    : gzRunning ? (gz.handler === false ? 'Gazebo is running without the GCS handler ( update pluto_swarm ).' : gzFull)
    : gz ? 'Gazebo is not running: Start configuration starts it with your drone count.' : ''

  const run = async (key, fn) => {
    setBusy(key); setErr('')
    try { await fn(); return true } catch (e) { setErr(e.message); if (e.fields) setFieldErrors(e.fields); return false } finally { setBusy('') }
  }
  const cmd = (action, extra = {}) => run(action, () => sendCommand(session.token, { source, action, scope: 'all', ...extra }))

  const why = !allowed ? 'Observers can watch but not command.'
    : !enabled ? 'Commands to the real drones are switched off in fleet.yaml ( gcs.commands.enabled ) until a drone-side handler is tested. Rehearse in Simulation.'
    : !linked ? ({ sim: 'The simulator is not connected yet. Restart it if this lasts.', gazebo: '', real: 'Not connected to the drones.' }[source])
    : ''
  const c = snap?.command
  const running = RUNNING.includes(state)

  return (
    <section className="panel swarm" aria-label="Swarm controls">
      <header className="swarm-h">
        <h2>Swarm</h2>
        {source === 'real' ? (() => {
          const all = snap?.drones || []
          const on = all.filter((d) => ['ok', 'weak'].includes(d.link?.state)).length
          return <span className={`link-state tone-${!linked ? 'err' : on ? 'ok' : 'warn'}`}><i className="led" />{linked ? `${on} of ${all.length} drones online` : 'Not connected'}</span>
        })() : <span className={`link-state tone-${linked ? 'ok' : 'err'}`}><i className="led" />{linked ? { sim: 'Simulator connected', gazebo: 'Gazebo connected' }[source] : 'Not connected'}</span>}
      </header>

      <button className="go" disabled={!canStart || running || !!busy || !m || preparing}
        onClick={() => { setErr(''); setFieldErrors({}); setAsk('mission') }}>
        <span className="go-ic"><IconPlay width={22} height={22} /></span>
        <span className="go-t">
          <b>{busy === 'start' ? 'Starting…' : preparing ? 'Preparing Gazebo…' : running ? 'Mission running' : 'Start configuration'}</b>
          <small>{m ? `${m.kind === 'line' ? 'Line' : 'Circle'}, ${nFly} drone${nFly === 1 ? '' : 's'}, ${m.speed_mps} m/s` : 'Loading settings…'}</small>
        </span>
      </button>

      <div className="tiles four">
        <button className="tile" disabled={!canCommand || !flying || !!busy} onClick={() => cmd('hover')}>
          <span className="tile-ic"><IconHover width={20} height={20} /></span><b>Hover all</b><small>Hold position</small>
        </button>
        <button className="tile" disabled={!canCommand || !flying || !!busy || c?.action !== 'hover' || c?.status === 'failed'} onClick={() => cmd('resume')}>
          <span className="tile-ic"><IconPlay width={18} height={18} /></span><b>Resume</b><small>{source === 'real' ? 'Mission from slots' : 'Where it paused'}</small>
        </button>
        <button className="tile warn" disabled={!allowed || busy === 'land'} onClick={() => cmd('land')}>
          <span className="tile-ic"><IconLand width={20} height={20} /></span><b>Emergency land</b><small>All active drones</small>
        </button>
        <HoldButton className="tile danger" disabled={!canCommand || !!busy} onHeld={() => { setCutIds([]); setAsk('cutone') }} label="Emergency cutoff for the drones you pick, hold for 1.5 seconds">
          <span className="tile-ic"><IconPower width={20} height={20} /></span><b>Cutoff</b>
        </HoldButton>
      </div>

      {source === 'real' && <MaintenanceBar session={session} allowed={allowed && !flying} />}

      <div className="swarm-foot">
        {source === 'gazebo' ? (
          <div className="foot-row">
            {gzRunning && (
              <button className="btn ghost sm" disabled={!allowed || preparing || busy === 'gzl'}
                onClick={() => (flying ? setAsk('gzrestart') : run('gzl', async () => { await launchGazebo(session.token, gzSpawned); await detect() }))}>
                <IconRestart width={15} height={15} /> {busy === 'gzl' ? 'Restarting…' : 'Restart simulation'}
              </button>
            )}
            {gzRunning && !linked && !preparing && (
              <button className="btn sm link-go" disabled={!allowed || busy === 'conn'} onClick={() => run('conn', () => connectDrones(session.token, source))}>
                <IconLink width={15} height={15} /> {busy === 'conn' ? 'Connecting…' : 'Connect'}
              </button>
            )}
            {(gzRunning || gz?.launch?.running) && (
              <button className="btn ghost sm" disabled={!allowed || busy === 'gzs'} onClick={() => run('gzs', async () => { await stopGazebo(session.token); await detect() })}>Stop Gazebo</button>
            )}
            <button className="btn ghost sm" onClick={detect} disabled={gz?.checking}>{gz?.checking ? 'Checking…' : 'Check again'}</button>
          </div>
        ) : source !== 'sim' ? (
          linked || proc?.running
            ? <button className="btn ghost sm" disabled={!allowed || busy === 'conn'} onClick={() => run('conn', () => disconnectDrones(session.token, source))}><IconLink width={15} height={15} /> {source === 'gazebo' ? 'Disconnect Gazebo' : 'Disconnect drones'}</button>
            : <button className="btn sm link-go" disabled={!allowed || busy === 'conn'} onClick={() => run('conn', () => connectDrones(session.token, source))}><IconLink width={15} height={15} /> {busy === 'conn' ? 'Connecting…' : source === 'gazebo' ? 'Connect to Gazebo' : 'Connect to all drones'}</button>
        ) : (
          <button className="btn ghost sm" disabled={!allowed || busy === 'restart'} onClick={() => (flying ? setAsk('restart') : run('restart', () => restartSim(session.token)))}>
            <IconRestart width={15} height={15} /> {busy === 'restart' ? 'Restarting…' : 'Restart simulation'}
          </button>
        )}
        <p className="swarm-status" role="status" title={gzFull || undefined}>
          {err && ask !== 'mission' ? <span className="tone-err">{err}</span>
            : preparing && gz?.step ? <span className="tone-warn">{gz.step}</span>
            : source === 'gazebo' && !linked && gzLine ? <span className={`tone-${gzRunning ? 'ok' : gz?.checking ? 'mute' : 'warn'}`}>{gzLine}</span>
            : why ? <span className="muted">{why}</span>
            : c ? <span className={`tone-${c.status === 'failed' ? 'err' : c.status === 'acknowledged' ? 'ok' : 'warn'}`}>{c.label}: {STATUS_WORD[c.status] || c.status}{c.detail ? `. ${c.detail}` : ''}</span>
            : <span className="muted">Press Start configuration to set up and fly.</span>}
        </p>
      </div>
      {source !== 'sim' && proc && !proc.running && proc.exit_code != null && proc.tail?.length > 0 && (
        <details className="proc-tail"><summary>Bridge stopped ( exit {proc.exit_code} )</summary><pre>{proc.tail.join('\n')}</pre></details>
      )}

      {ask === 'mission' && (
        <MissionDialog mission={mission} arena={appCfg.arena} drones={appCfg.drones} source={source} role={role} token={session.token}
          busy={busy === 'start'} error={err} serverErrors={fieldErrors}
          onCancel={() => { setAsk(null); setErr(''); setFieldErrors({}) }}
          onStart={async (mc) => {
            setBusy('start'); setErr('')
            try { await sendCommand(session.token, { source, action: 'start', scope: 'all', mission: mc }); setAsk(null) }
            catch (e) {
              if (e.data?.code === 'LOW_BATTERY') { setLowBatt({ mission: mc, low: e.data.low, limit_v: e.data.limit_v }); setAsk('lowbatt') }
              else { setErr(e.message); if (e.fields) setFieldErrors(e.fields) }
            } finally { setBusy('') }
          }} />
      )}
      {ask === 'cutoff' && (
        <ConfirmDialog title="Cut the motors on every drone?" confirmLabel="Cut motors now" busy={busy === 'cutoff'} error={err}
          onCancel={() => { setAsk(null); setErr('') }}
          onConfirm={async () => { if (await cmd('cutoff', { confirm: 'CUTOFF' })) setAsk(null) }}>
          <p>All {source === 'real' ? '' : 'simulated '}drones stop their motors at once and <b>fall</b>. Use Emergency land unless a drone is a danger in the air.</p>
          {source === 'real' && <p>A drone that has lost its Wi-Fi link will not get this command: keep the physical procedure ready.</p>}
        </ConfirmDialog>
      )}
      {ask === 'lowbatt' && lowBatt && (
        <ConfirmDialog title="Low battery" confirmLabel="Fly anyway" busy={busy === 'start'} error={err}
          onCancel={() => { setAsk(null); setLowBatt(null); setErr('') }}
          onConfirm={async () => { if (await cmd('start', { mission: lowBatt.mission, allow_low_battery: true })) { setAsk(null); setLowBatt(null) } }}>
          <p>{lowBatt.low.length === 1 ? 'This drone is' : 'These drones are'} below {lowBatt.limit_v} V:</p>
          <ul className="maint-list">
            {lowBatt.low.map((x) => (
              <li key={x.name}><b>{x.name}</b> <span className="tone-err mono">{x.v != null ? `${x.v} V` : 'no battery reading'}</span></li>
            ))}
          </ul>
          <p>A Pluto may not hold height on a weak pack. Fly the mission on low battery?</p>
        </ConfirmDialog>
      )}
      {ask === 'cutone' && (
        <ConfirmDialog title="Cut the motors on which drones?"
          confirmLabel={cutIds.length ? `Cut ${snap.drones.filter((d) => cutIds.includes(d.id)).map((d) => d.name).join(', ')} now` : 'Pick drones'} busy={busy === 'cutoff'} error={err}
          onCancel={() => { setAsk(null); setErr('') }}
          onConfirm={async () => { if (cutIds.length && await run('cutoff', () => sendCommand(session.token, { source, action: 'cutoff', scope: cutIds.join(','), confirm: 'CUTOFF' }))) setAsk(null) }}>
          <p>The drones you tick stop their motors at once and are <b>disarmed</b>; they fall. The others keep flying. E-STOP in the top bar cuts every drone.</p>
          <ul className="maint-list" role="group">
            {(snap?.drones || []).slice().sort((a, b) => (b.flying ? 1 : 0) - (a.flying ? 1 : 0) || a.id - b.id).map((d) => (
              <li key={d.id}><label>
                <input type="checkbox" checked={cutIds.includes(d.id)} onChange={() => setCutIds((p) => (p.includes(d.id) ? p.filter((x) => x !== d.id) : [...p, d.id]))} />
                <i style={{ '--c': d.color }} /><b>{d.name}</b><span className="mono muted">{d.ip}</span>
                <span className={`maint-st tone-${d.flying ? 'warn' : d.link?.state === 'ok' ? 'ok' : 'mute'}`}>{d.flying ? 'Flying' : d.link?.state === 'ok' ? 'Online' : 'Offline'}</span>
              </label></li>
            ))}
          </ul>
          {(snap?.drones || []).some((d) => d.flying) && (
            <button type="button" className="btn ghost sm" onClick={() => setCutIds(snap.drones.filter((d) => d.flying).map((d) => d.id))}>Tick every flying drone</button>
          )}
        </ConfirmDialog>
      )}
      {ask === 'gzrestart' && (
        <ConfirmDialog title="Restart Gazebo?" confirmLabel="Restart" danger={false} busy={busy === 'gzl'} error={err}
          onCancel={() => setAsk(null)}
          onConfirm={async () => { if (await run('gzl', async () => { await launchGazebo(session.token, gzSpawned); await detect() })) setAsk(null) }}>
          <p>Gazebo drones are flying. Restarting closes Gazebo and starts it again with {gzSpawned} drones on their pads.</p>
        </ConfirmDialog>
      )}
      {ask === 'restart' && (
        <ConfirmDialog title="Restart the simulation?" confirmLabel="Restart" danger={false} busy={busy === 'restart'} error={err}
          onCancel={() => setAsk(null)}
          onConfirm={async () => { if (await run('restart', () => restartSim(session.token))) setAsk(null) }}>
          <p>Simulated drones are flying. Restarting puts every drone back on its pad and clears the trails and log.</p>
        </ConfirmDialog>
      )}
    </section>
  )
}
