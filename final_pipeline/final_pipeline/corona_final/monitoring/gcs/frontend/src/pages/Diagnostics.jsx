import { useEffect, useMemo, useState } from 'react'
import { NetworkTopology, SignalBars, bars } from '../components/RouterIcon.jsx'
import { IconCheck, IconWarn, IconX } from '../components/icons.jsx'
import { getSystem } from '../services/api.js'

const fmt = (t) => new Date(t * 1000).toLocaleTimeString([], { hour12: false })
const TONE = { ok: 'ok', weak: 'warn', lost: 'err', unknown: 'mute', low: 'warn', critical: 'err' }


export default function Diagnostics({ snap, cfg, events, token }) {
  const [sys, setSys] = useState(null)
  const [level, setLevel] = useState('all')
  const [drone, setDrone] = useState('all')

  useEffect(() => {
    let live = true
    const load = () => getSystem(token).then((s) => live && setSys(s)).catch(() => {})
    load(); const i = setInterval(load, 10000)
    return () => { live = false; clearInterval(i) }
  }, [token])

  const shown = useMemo(() => events.filter((e) => (level === 'all' || e.level === level) && (drone === 'all' || String(e.drone) === drone)).slice().reverse(), [events, level, drone])

  return (
    <div className="page diag">
      <div className="col">
        <section className="panel net-map">
          <header className="ph"><h2>Network</h2><span className="hint">Live links from the router to each drone</span></header>
          <NetworkTopology snap={snap} cfg={cfg} system={sys} />
        </section>
        <section className="panel">
          <header className="ph"><h2>Drones</h2></header>
          <div className="tscroll">
            <table className="grid">
              <thead><tr><th>Drone</th><th>IP</th><th>Wi-Fi</th><th>Latency · loss</th><th>Rate ctrl / pose</th><th>Last data</th><th>Battery</th><th>Camera</th><th>Error</th></tr></thead>
              <tbody>
                {snap.drones.map((d) => (
                  <tr key={d.id}>
                    <td><i className="dot" style={{ background: d.color }} />{d.name}</td>
                    <td className="mono">{d.ip}</td>
                    <td><span className={`pill tone-${TONE[d.link.state]}`}>{d.link.state}</span> <SignalBars level={bars(d.link)} /></td>
                    <td>{d.link.latency_ms != null ? `${Math.round(d.link.latency_ms)} ms` : '-'} · {d.link.loss != null ? `${d.link.loss}%` : '-'}{d.link.rssi != null && <small> {d.link.rssi} dBm</small>}</td>
                    <td>{d.rates.control_hz} / {d.rates.pose_hz} Hz</td>
                    <td>{d.link.age != null ? `${d.link.age.toFixed(1)} s` : 'never'}</td>
                    <td><span className={`pill tone-${TONE[d.battery.level]}`}>{d.battery.pct != null ? `${d.battery.pct}%` : '-'}</span> <small>{d.battery.v != null ? `${d.battery.v} V` : ''}</small></td>
                    <td><span className={`pill tone-${d.camera.state === 'in_view' ? 'ok' : d.camera.state === 'unknown' ? 'mute' : 'err'}`}>{d.camera.state.replace(/_/g, ' ')}</span></td>
                    <td>{d.error ? `${d.error.norm.toFixed(2)} m` : '-'}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
        </section>
        <section className="panel">
          <header className="ph"><h2>ROS 2 topics</h2><span className="hint">Edit names in config/fleet.yaml and camera.yaml</span></header>
          <div className="tscroll">
            <table className="grid">
              <thead><tr><th>Topic</th><th>Rate</th><th>Last message</th><th /></tr></thead>
              <tbody>
                {snap.topics.map((t) => {
                  const stale = t.age == null || t.age > 2
                  return (
                    <tr key={t.name}>
                      <td className="mono">{t.name}</td>
                      <td>{t.hz} Hz</td>
                      <td>{t.age == null ? 'never' : `${t.age} s ago`}</td>
                      <td><span className={`pill tone-${stale ? 'err' : 'ok'}`}>{stale ? <><IconX width={12} height={12} /> stale</> : <><IconCheck width={12} height={12} /> live</>}</span></td>
                    </tr>
                  )
                })}
              </tbody>
            </table>
          </div>
        </section>
        <section className="panel">
          <header className="ph"><h2>Active alerts</h2><span className="hint">{snap.alerts.length} active</span></header>
          {snap.alerts.length === 0 ? <p className="empty"><IconCheck width={16} height={16} /> No active alerts.</p> : (
            <ul className="alerts">
              {snap.alerts.map((a) => (
                <li key={a.code + a.drone} className={`tone-${a.level === 'error' ? 'err' : 'warn'}`}>
                  {a.level === 'error' ? <IconX width={16} height={16} /> : <IconWarn width={16} height={16} />}
                  <span>{a.msg}</span><small>since {fmt(a.since)}</small>
                </li>
              ))}
            </ul>
          )}
        </section>
      </div>

      <div className="col">
        <section className="panel logpanel">
          <header className="ph"><h2>Event log</h2>
            <div className="toggles">
              <select value={level} onChange={(e) => setLevel(e.target.value)} aria-label="Level"><option value="all">All levels</option><option value="error">Errors</option><option value="warn">Warnings</option><option value="info">Info</option></select>
              <select value={drone} onChange={(e) => setDrone(e.target.value)} aria-label="Drone"><option value="all">All drones</option>{snap.drones.map((d) => <option key={d.id} value={d.id}>{d.name}</option>)}</select>
            </div>
          </header>
          <ul className="log">
            {shown.length === 0 && <li className="empty">No events match.</li>}
            {shown.map((e) => (
              <li key={e.id} className={`lv-${e.level}`}>
                <time>{fmt(e.t)}</time>
                <span className="lvl">{e.level}</span>
                <span>{e.msg}</span>
              </li>
            ))}
          </ul>
        </section>
      </div>
    </div>
  )
}
