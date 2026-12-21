import { useEffect, useRef, useState } from 'react'
import { IconCheck, IconWarn, IconX } from './icons.jsx'

export function overallLink(drones = []) {
  const states = drones.map((d) => d.link.state)
  if (!states.length || states.every((s) => s === 'unknown')) return 'unknown'
  if (states.every((s) => s === 'lost')) return 'down'
  if (states.some((s) => s === 'lost')) return 'degraded'
  if (states.some((s) => s === 'weak')) return 'weak'
  return 'ok'
}
const TONE = { ok: 'ok', weak: 'warn', degraded: 'warn', down: 'err', unknown: 'mute', lost: 'err' }
const ARCS = { ok: 3, weak: 2, degraded: 2, down: 0, unknown: 1 }

export function bars(link) {
  if (link.state === 'lost' || link.state === 'unknown') return 0
  if (link.rssi != null) return link.rssi > -55 ? 4 : link.rssi > -65 ? 3 : link.rssi > -75 ? 2 : 1
  return link.state === 'ok' ? 4 : 2
}

export function SignalBars({ level }) {
  return (
    <span className="bars" aria-label={`${level} of 4 bars`}>
      {[1, 2, 3, 4].map((i) => <i key={i} className={i <= level ? 'on' : ''} style={{ height: 3 + i * 3 }} />)}
    </span>
  )
}

export function RouterGlyph({ state = 'ok', activity = 0, size = 44 }) {
  const tone = TONE[state]
  const arcs = ARCS[state]
  return (
    <svg className={`router router-${tone}`} width={size} height={size * 0.82} viewBox="0 0 56 46" aria-hidden="true">
      <g className="router-arcs">
        {[0, 1, 2].map((i) => (
          <path key={i} d={['M22 15 a8 8 0 0 1 12 0', 'M18 10.5 a14 14 0 0 1 20 0', 'M14 6 a20 20 0 0 1 28 0'][i]}
            className={`arc ${i < arcs ? 'on' : ''}`} style={{ animationDelay: `${i * 0.18}s` }} />
        ))}
      </g>
      <g className="router-body">
        <line x1="12" y1="27" x2="8" y2="14" className="ant" /><circle cx="8" cy="13" r="1.6" className="ant-tip" />
        <line x1="44" y1="27" x2="48" y2="14" className="ant" /><circle cx="48" cy="13" r="1.6" className="ant-tip" />
        <rect x="4" y="26" width="48" height="15" rx="4" className="shell" />
        {[0, 1, 2, 3].map((i) => (
          <circle key={i} cx={14 + i * 7} cy="33.5" r="1.8" className={`led ${state === 'down' ? '' : 'on'}`}
            style={{ animationDuration: `${Math.max(0.25, 1.4 - activity / 14) + i * 0.13}s` }} />
        ))}
        <rect x="40" y="31.5" width="8" height="4" rx="1" className="port" />
      </g>
      {state === 'down' && <path d="M20 4l16 16M36 4L20 20" className="cut" />}
    </svg>
  )
}

export default function RouterWidget({ snap, cfg }) {
  const [open, setOpen] = useState(false)
  const ref = useRef(null)
  useEffect(() => {
    const h = (e) => { if (ref.current && !ref.current.contains(e.target)) setOpen(false) }
    const k = (e) => e.key === 'Escape' && setOpen(false)
    document.addEventListener('mousedown', h); document.addEventListener('keydown', k)
    return () => { document.removeEventListener('mousedown', h); document.removeEventListener('keydown', k) }
  }, [])

  const drones = snap?.drones ?? []
  const state = overallLink(drones)
  const online = drones.filter((d) => d.link.state === 'ok' || d.link.state === 'weak').length
  const activity = drones.reduce((a, d) => a + (d.rates.control_hz || 0), 0) / Math.max(1, drones.length)
  const label = { ok: 'Network good', weak: 'Weak link', degraded: 'Link lost on some drones', down: 'All links down', unknown: 'Waiting for drones' }[state]

  return (
    <div className="router-widget" ref={ref}>
      <button className={`router-btn tone-${TONE[state]}`} onClick={() => setOpen((o) => !o)} aria-expanded={open} aria-haspopup="dialog"
        title={`${label} - click for details`}>
        <RouterGlyph state={state} activity={activity} />
        <span className="router-txt"><b>{online}/{drones.length || 4}</b><small>online</small></span>
      </button>
      {open && (
        <div className="router-pop" role="dialog" aria-label="Wi-Fi details">
          <header>
            <RouterGlyph state={state} activity={activity} size={38} />
            <div><strong>{cfg?.router?.ssid || 'Wi-Fi'}</strong><span>Router {cfg?.router?.ip || '-'} · {label}</span></div>
          </header>
          <ul>
            {drones.map((d) => {
              const tone = TONE[d.link.state]
              const Icon = tone === 'ok' ? IconCheck : tone === 'warn' ? IconWarn : tone === 'err' ? IconX : IconWarn
              return (
                <li key={d.id}>
                  <i className="dot" style={{ background: d.color }} />
                  <span className="nm">{d.name}<small>{d.ip}</small></span>
                  <SignalBars level={bars(d.link)} />
                  <span className="num">{d.link.latency_ms != null ? `${Math.round(d.link.latency_ms)} ms` : '-'}</span>
                  <span className={`pill tone-${tone}`}><Icon width={12} height={12} />{d.link.state}</span>
                </li>
              )
            })}
          </ul>
        </div>
      )}
    </div>
  )
}

export function NetworkTopology({ snap, cfg, system }) {
  const drones = snap?.drones ?? []
  const state = overallLink(drones)
  const W = 560, H = 292
  const rx = W / 2, ry = 68
  const n = Math.max(drones.length, 1)
  const pos = drones.map((_, i) => [72 + (i * (W - 144)) / Math.max(1, n - 1), 214])
  return (
    <svg viewBox={`0 0 ${W} ${H}`} className="topo" role="img" aria-label="Network topology">
      <g transform={`translate(${rx - 34},8)`}><RouterGlyph state={state} activity={6} size={68} /></g>
      <text x={rx - 48} y="36" textAnchor="end" className="t-main">{cfg?.router?.ssid || 'Router'}</text>
      <text x={rx - 48} y="51" textAnchor="end" className="t-sub">{cfg?.router?.ip || '-'}</text>
      <g className="node">
        <title>GCS computer {system?.lan_ip || ''}</title>
        <line x1={rx + 44} y1="38" x2={rx + 112} y2="38" className="wire ok flow" />
        <g transform={`translate(${rx + 150},18)`}>
          <rect x="-24" y="0" width="48" height="31" rx="4" className="shell" /><rect x="-30" y="34" width="60" height="5" rx="2" className="shell" />
          <text y="57" textAnchor="middle" className="t-main">GCS computer</text>
          <text y="71" textAnchor="middle" className="t-sub">{system?.lan_ip || '-'}</text>
        </g>
      </g>
      {drones.map((d, i) => {
        const [x, y] = pos[i]
        const tone = TONE[d.link.state]
        const my = (ry + y - 30) / 2
        return (
          <g key={d.id} className="node link">
            <title>{`${d.name} · ${d.ip} · ${d.link.state}${d.link.latency_ms != null ? ` · ${Math.round(d.link.latency_ms)} ms` : ''}`}</title>
            <path d={`M${rx},${ry} C ${rx},${my} ${x},${my} ${x},${y - 30}`}
              className={`wire ${tone} ${d.link.state === 'lost' ? '' : 'flow'} ${d.link.state === 'weak' ? 'slow' : ''}`} />
            {d.link.state === 'lost' && <g transform={`translate(${(rx + x) / 2},${my})`} className="cutmark"><circle r="10" /><path d="M-4-4l8 8M4-4l-8 8" /></g>}
            <g transform={`translate(${x},${y})`}>
              <circle r="28" className={`drone-node ${tone}`} style={{ stroke: d.color }} />
              <g stroke={d.color} strokeWidth="2.2" strokeLinecap="round" fill="none">
                <path d="M-12-12L12 12M12-12L-12 12" /><circle cx="-12" cy="-12" r="5" /><circle cx="12" cy="-12" r="5" /><circle cx="-12" cy="12" r="5" /><circle cx="12" cy="12" r="5" />
              </g>
              <text y="4" textAnchor="middle" className="t-id">{d.id}</text>
              <text y="47" textAnchor="middle" className="t-main">{d.name}</text>
              <text y="61" textAnchor="middle" className="t-sub">{d.ip}</text>
              <text y="75" textAnchor="middle" className="t-sub">{d.link.latency_ms != null && d.link.state !== 'lost' ? `${Math.round(d.link.latency_ms)} ms` : d.link.state === 'lost' ? 'no link' : ''}</text>
            </g>
          </g>
        )
      })}
    </svg>
  )
}
