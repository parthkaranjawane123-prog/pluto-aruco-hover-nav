const base = { width: 16, height: 16, viewBox: '0 0 24 24', fill: 'none', stroke: 'currentColor', strokeWidth: 2, strokeLinecap: 'round', strokeLinejoin: 'round', 'aria-hidden': true }

export const IconWifi = (p) => <svg {...base} {...p}><path d="M5 12.5a10 10 0 0 1 14 0"/><path d="M8.5 16a5 5 0 0 1 7 0"/><circle cx="12" cy="19.2" r="1" fill="currentColor"/><path d="M2 9a14.5 14.5 0 0 1 20 0"/></svg>
export const IconBattery = (p) => <svg {...base} {...p}><rect x="2" y="7" width="17" height="10" rx="2"/><path d="M22 11v2"/><path d="M6 10.5v3M10 10.5v3"/></svg>
export const IconCamera = (p) => <svg {...base} {...p}><path d="M3 8a2 2 0 0 1 2-2h2l1.5-2h7L17 6h2a2 2 0 0 1 2 2v10a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2z"/><circle cx="12" cy="13" r="3.5"/></svg>
export const IconChip = (p) => <svg {...base} {...p}><rect x="6" y="6" width="12" height="12" rx="2"/><path d="M9 2v4M15 2v4M9 18v4M15 18v4M2 9h4M2 15h4M18 9h4M18 15h4"/></svg>
export const IconCheck = (p) => <svg {...base} {...p}><path d="M5 12.5l4.5 4.5L19 7.5"/></svg>
export const IconWarn = (p) => <svg {...base} {...p}><path d="M12 3.5l9.5 16.5h-19z"/><path d="M12 10v4.5"/><circle cx="12" cy="17.2" r=".6" fill="currentColor"/></svg>
export const IconX = (p) => <svg {...base} {...p}><path d="M6 6l12 12M18 6L6 18"/></svg>
export const IconDash = (p) => <svg {...base} {...p}><path d="M6 12h12"/></svg>
export const IconReturn = (p) => <svg {...base} {...p}><path d="M4 12a8 8 0 1 0 3-6.2"/><path d="M4 4v4.5h4.5"/></svg>
export const IconLock = (p) => <svg {...base} {...p}><rect x="5" y="11" width="14" height="9" rx="2"/><path d="M8 11V8a4 4 0 0 1 8 0v3"/></svg>
export const IconUser = (p) => <svg {...base} {...p}><circle cx="12" cy="8" r="4"/><path d="M4 21a8 8 0 0 1 16 0"/></svg>
export const IconEye = (p) => <svg {...base} {...p}><path d="M2 12s3.5-7 10-7 10 7 10 7-3.5 7-10 7S2 12 2 12z"/><circle cx="12" cy="12" r="3"/></svg>
export const IconEyeOff = (p) => <svg {...base} {...p}><path d="M3 3l18 18"/><path d="M10.6 6.1A9.7 9.7 0 0 1 12 6c6.5 0 10 6 10 6a17 17 0 0 1-3.2 3.9M6.6 7.6A16.7 16.7 0 0 0 2 12s3.5 7 10 7a9.6 9.6 0 0 0 4-.9"/><path d="M9.9 9.9a3 3 0 0 0 4.2 4.2"/></svg>
export const IconStop = (p) => <svg {...base} {...p}><path d="M8 3h8l5 5v8l-5 5H8l-5-5V8z"/><path d="M8.5 12h7"/></svg>

export function MissionGlyph({ kind, size = 34, dropped = [], n = 4 }) {
  const pts = []
  if (kind === 'circle') for (let i = 0; i < n; i++) { const a = (2 * Math.PI * i) / n - Math.PI / 2; pts.push([17 + 10 * Math.cos(a), 17 + 10 * Math.sin(a)]) }
  else for (let i = 0; i < n; i++) pts.push([5 + (24 * i) / Math.max(1, n - 1), 17])
  return (
    <svg width={size} height={size} viewBox="0 0 34 34" aria-hidden="true">
      {kind === 'circle' ? <circle cx="17" cy="17" r="10" fill="none" stroke="currentColor" strokeOpacity=".35" strokeDasharray="2 3" /> :
        <line x1="5" y1="17" x2="29" y2="17" stroke="currentColor" strokeOpacity=".35" strokeDasharray="2 3" />}
      {pts.map(([x, y], i) => <circle key={i} cx={x} cy={y} r="3.2" fill={dropped.includes(i) ? 'none' : 'currentColor'} stroke="currentColor" strokeOpacity={dropped.includes(i) ? .4 : 1} />)}
    </svg>
  )
}

export const IconLive = (p) => <svg {...base} {...p}><rect x="2.5" y="6" width="13" height="12" rx="2.5"/><path d="M15.5 10.5l6-3.5v10l-6-3.5"/></svg>
export const IconRoute = (p) => <svg {...base} {...p}><circle cx="6" cy="18" r="2.2"/><circle cx="18" cy="6" r="2.2"/><path d="M8.2 18H15a3 3 0 0 0 0-6H9a3 3 0 0 1 0-6h6.8" strokeDasharray="2.4 2.6"/></svg>
export const IconCube = (p) => <svg {...base} {...p}><path d="M12 2.8l8 4.6v9.2l-8 4.6-8-4.6V7.4z"/><path d="M4 7.4l8 4.6 8-4.6M12 12v9.2"/></svg>
export const IconPulse = (p) => <svg {...base} {...p}><path d="M2.5 12h4l2.5-6 4 12 2.6-6h5.9"/></svg>
export const IconLogout = (p) => <svg {...base} {...p}><path d="M14 4h4a2 2 0 0 1 2 2v12a2 2 0 0 1-2 2h-4"/><path d="M10 16l-4-4 4-4M6 12h10"/></svg>
export const IconChevron = ({ dir = 'up', ...p }) => <svg {...base} {...p} style={{ transform: `rotate(${{ up: 0, right: 90, down: 180, left: 270 }[dir]}deg)` }}><path d="M6 14.5l6-6 6 6"/></svg>
export const IconTarget = (p) => <svg {...base} {...p}><circle cx="12" cy="12" r="7"/><circle cx="12" cy="12" r="2"/><path d="M12 2v3M12 19v3M2 12h3M19 12h3"/></svg>
export const IconTrail = (p) => <svg {...base} {...p}><path d="M3 18c3-6 6 2 9-4s6-7 9-9" strokeDasharray="0.5 3.2"/></svg>
export const IconRecenter = (p) => <svg {...base} {...p}><path d="M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5"/><circle cx="12" cy="12" r="2.5"/></svg>
export const IconDrone = (p) => <svg {...base} {...p}><path d="M7 7l10 10M17 7L7 17"/><circle cx="6" cy="6" r="2.6"/><circle cx="18" cy="6" r="2.6"/><circle cx="6" cy="18" r="2.6"/><circle cx="18" cy="18" r="2.6"/><rect x="9.5" y="9.5" width="5" height="5" rx="1.2"/></svg>
export const IconPlay = (p) => <svg {...base} {...p}><path d="M8 5.5v13l10.5-6.5z" fill="currentColor"/></svg>
export const IconHover = (p) => <svg {...base} {...p}><path d="M4 8h16M4 16h16" strokeDasharray="2 3"/><circle cx="12" cy="12" r="2.6"/></svg>
export const IconLand = (p) => <svg {...base} {...p}><path d="M12 3.5v11M7.5 10l4.5 4.5 4.5-4.5"/><path d="M4 20h16"/></svg>
export const IconPower = (p) => <svg {...base} {...p}><path d="M12 3v8"/><path d="M6.7 6.6a8 8 0 1 0 10.6 0"/></svg>
export const IconRestart = (p) => <svg {...base} {...p}><path d="M20 12a8 8 0 1 1-2.5-5.8"/><path d="M20 4.5v4.5h-4.5"/></svg>
export const IconLink = (p) => <svg {...base} {...p}><path d="M10 14a4.5 4.5 0 0 0 6.4 0l3-3a4.5 4.5 0 0 0-6.4-6.4l-1 1"/><path d="M14 10a4.5 4.5 0 0 0-6.4 0l-3 3a4.5 4.5 0 0 0 6.4 6.4l1-1"/></svg>
