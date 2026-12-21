import { IconCube, IconDrone, IconLive, IconLogout, IconPulse, IconRoute, IconChip } from './icons.jsx'

export const TABS = [
  ['live', 'Live', IconLive],
  ['sim', 'Simulation', IconCube],
  ['drones', 'Drones', IconDrone],
  ['plan', 'Plan 3D', IconRoute],
  ['runs', 'Runs', IconChip],
  ['net', 'Network', IconPulse],
]

export default function Rail({ tab, setTab, alertsCount, session, onLogout }) {
  const initials = session.user.username.slice(0, 1).toUpperCase()
  return (
    <nav className="rail" aria-label="Screens">
      <div className="rail-brand" title="Pluto ground control">
        <svg width="26" height="26" viewBox="0 0 32 32" aria-hidden="true">
          <path d="M9 9l14 14M23 9L9 23" stroke="currentColor" strokeWidth="2.4" strokeLinecap="round" />
          {[[9, 9], [23, 9], [9, 23], [23, 23]].map(([x, y]) => <circle key={x + '' + y} cx={x} cy={y} r="4.2" fill="none" stroke="currentColor" strokeWidth="2.2" />)}
          <circle cx="16" cy="16" r="3.2" fill="currentColor" />
        </svg>
      </div>
      <ul className="rail-tabs" role="tablist" aria-orientation="vertical">
        {TABS.map(([k, label, Icon]) => (
          <li key={k}>
            <button role="tab" aria-selected={tab === k} className={tab === k ? 'on' : ''} onClick={() => setTab(k)}>
              <Icon width={21} height={21} />
              <span>{label}</span>
              {k === 'net' && alertsCount > 0 && <span className="rail-badge" aria-label={`${alertsCount} active alerts`}>{alertsCount}</span>}
            </button>
          </li>
        ))}
      </ul>
      <div className="rail-foot">
        <span className="avatar" title={`${session.user.username} · ${session.user.role}`}>{initials}</span>
        <button className="rail-out" onClick={onLogout} aria-label="Sign out" title="Sign out"><IconLogout width={19} height={19} /></button>
      </div>
    </nav>
  )
}
