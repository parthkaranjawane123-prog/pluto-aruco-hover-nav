import { MissionGlyph, IconWarn } from './icons.jsx'

const STATE = { running: ['ok', 'Running'], idle: ['mute', 'Idle'], complete: ['mute', 'Complete'], replanning: ['warn', 'Replanning'], aborted: ['err', 'Aborted'] }

export default function MissionBanner({ mission }) {
  const m = mission
  const cfgN = m.configured_drones?.length || 4
  const act = m.active_drones || []
  const dropped = (m.configured_drones || []).filter((i) => !act.includes(i))
  const last = m.replans?.[m.replans.length - 1]
  const [tone, stateLabel] = STATE[m.state] || ['mute', m.state]
  const recent = last && Date.now() / 1000 - last.t < 20
  const droppedIdx = dropped.map((id) => (m.configured_drones || []).indexOf(id))
  return (
    <section className="mbanner" aria-label="Mission">
      <div className="mglyph"><MissionGlyph kind={m.kind} n={cfgN} size={40} dropped={m.kind === 'circle' ? [] : droppedIdx} /></div>
      <div className="mtitle">
        <b>{m.name}</b>
        <span className={`pill tone-${tone}`}>{stateLabel}</span>
      </div>
      <div className="mcount"><b>{act.length}</b><span>of {cfgN} drones flying this mission</span></div>
      {m.replans?.length > 0 && (
        <div className={`replan ${recent ? 'fresh' : ''}`} role="status">
          <IconWarn width={18} height={18} />
          <div>
            <b>Replanned {m.replans[0].from} → {last.to} drone{last.to === 1 ? '' : 's'}</b>
            <span>{last.reason}</span>
          </div>
          {m.replans.length > 1 && <small>{m.replans.length} replans</small>}
        </div>
      )}
      {!m.replans?.length && m.kind !== 'none' && <div className="replan none">{act.length < cfgN ? `Planned with ${act.length} of ${cfgN} drones` : 'All drones in the mission - no replanning'}</div>}
    </section>
  )
}
