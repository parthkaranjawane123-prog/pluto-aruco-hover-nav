import { IconBattery, IconCamera, IconCheck, IconChip, IconReturn, IconWarn, IconWifi, IconX, IconDash } from './icons.jsx'

export function Chip({ tone, Icon, label, value, pulse }) {
  const T = tone === 'ok' ? IconCheck : tone === 'warn' ? IconWarn : tone === 'err' ? IconX : tone === 'good' ? IconReturn : IconDash
  return (
    <div className={`chip tone-${tone} ${pulse ? 'pulse' : ''}`}>
      <Icon className="chip-ic" width={17} height={17} />
      <div className="chip-t"><span>{label}</span><b>{value}</b></div>
      <T className="chip-state" width={15} height={15} />
    </div>
  )
}

export function failsafeView(d) {
  const f = d.failsafes
  const wifi = { ok: ['ok', 'Connected'], weak: ['warn', 'Weak'], lost: ['err', 'Lost'], unknown: ['mute', 'No data'] }[f.wifi]
  const batt = { ok: ['ok', 'OK'], low: ['warn', 'Low'], critical: ['err', 'Critical'], unknown: ['mute', 'No data'] }[f.battery]
  const cam = f.camera === 'recovered' ? ['good', 'Back in camera']
    : f.camera === 'lost' ? ['err', d.camera.lost_for != null ? `Out of camera ${d.camera.lost_for.toFixed(0)}s` : 'Out of camera']
    : f.camera === 'ok' ? ['ok', 'In camera'] : ['mute', 'No tag seen']
  const ctl = { ok: ['ok', 'Nominal'], failsafe: ['err', 'FAILSAFE'], offline: ['err', 'Offline'] }[f.controller]
  return { wifi, batt, cam, ctl }
}

export default function DroneCard({ d, compact = false }) {
  const v = failsafeView(d)
  const pct = d.battery.pct
  const bt = { ok: 'ok', low: 'warn', critical: 'err', unknown: 'mute' }[d.battery.level]
  const armTone = d.status === 'FAILSAFE' ? 'err' : d.status === 'ARMED' ? 'warn' : d.status === 'OFFLINE' ? 'err' : 'mute'
  return (
    <article className={`dcard ${d.in_mission ? '' : 'out'} st-${d.status.toLowerCase()} ${compact ? 'compact' : ''}`} style={{ '--c': d.color }}>
      <header>
        <span className="did-badge">{d.id}</span>
        <div className="dname"><b>{d.name}</b><small>{d.ip} · {d.tag_id == null ? 'no tag' : `tag ${d.tag_id}`}</small></div>
        <span className={`status tone-${armTone}`}>
          <i className="led" />{d.status === 'ARMED' ? 'ARMED' : d.status === 'DISARMED' ? 'DISARMED' : d.status}
        </span>
      </header>

      <div className="batt">
        <IconBattery width={18} height={18} className={`tone-${bt}`} />
        <div className="meter" role="meter" aria-valuenow={pct ?? 0} aria-valuemin={0} aria-valuemax={100} aria-label="Battery">
          <i className={`tone-${bt}`} style={{ width: `${pct ?? 0}%` }} />
        </div>
        <b className={`tone-${bt}`}>{pct != null ? `${pct}%` : '-'}</b>
        <small>{d.battery.v != null ? `${d.battery.v.toFixed(2)} V` : ''}</small>
      </div>

      <div className="meta">
        <span>{d.flying == null ? '' : d.flying ? 'Flying' : 'On ground'}</span>
        {d.mode != null && <span>Mode {d.mode}</span>}
        {!d.in_mission && <span className="removed">Removed from mission</span>}
        {d.error && !compact && <span className={d.error.norm > 0.35 ? 'tone-warn' : ''}>Error {d.error.norm.toFixed(2)} m</span>}
      </div>

      <div className="chips">
        <Chip Icon={IconWifi} label="Wi-Fi" tone={v.wifi[0]} value={v.wifi[1]} />
        <Chip Icon={IconBattery} label="Battery" tone={v.batt[0]} value={v.batt[1]} />
        <Chip Icon={IconCamera} label="Camera" tone={v.cam[0]} value={v.cam[1]} pulse={v.cam[0] === 'good'} />
        <Chip Icon={IconChip} label="Controller" tone={v.ctl[0]} value={v.ctl[1]} />
      </div>
    </article>
  )
}
