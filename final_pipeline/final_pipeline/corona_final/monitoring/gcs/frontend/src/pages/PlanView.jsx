import MissionBanner from '../components/MissionBanner.jsx'
import ScenePanel from '../components/ScenePanel.jsx'

const P = { drones: ['Drones', ''], spacing_m: ['Spacing', 'm'], radius_m: ['Radius', 'm'], height_m: ['Height', 'm'], amplitude_m: ['Wave amplitude', 'm'], period_s: ['Wave period', 's'], speed_mps: ['Speed', 'm/s'], laps: ['Laps', ''], crests_per_lap: ['Wave crests / lap', ''], waves: ['Waves', ''] }

export default function PlanView({ snap, cfg }) {
  const m = snap.mission
  const params = m?.params
  const keys = params ? Object.keys(P).filter((k) => params[k] != null && (params.kind === 'line' ? k !== 'radius_m' : k !== 'spacing_m')) : []
  const has = m && Object.keys(m.planned || {}).length > 0
  return (
    <div className="page plan">
      <MissionBanner mission={m} />
      <ScenePanel title="Planned trajectory" zoom={1.6} snap={snap} cfg={cfg} trails={{}} initial={{ actual: false, shadow: true }} toggles={['planned', 'targets', 'shadow', 'distances']}>
        {!has && <p className="scene-empty">No plan yet. Press Start configuration on Live or Simulation and the planned paths appear here.</p>}
      </ScenePanel>
      <aside className="panel plan-side">
        <header className="ph"><h2>Plan</h2></header>
        {params ? (
          <dl className="plan-params">
            <div><dt>Formation</dt><dd>{params.kind === 'line' ? 'Line' : 'Circle'}</dd></div>
            {keys.map((k) => <div key={k}><dt>{P[k][0]}</dt><dd>{params[k]} <small>{P[k][1]}</small></dd></div>)}
          </dl>
        ) : <p className="empty">The plan's settings show once a mission starts.</p>}
        <ul className="plan-legend">
          {snap.drones.filter((d) => m?.planned?.[String(d.id)]).map((d) => (
            <li key={d.id} style={{ '--c': d.color }}><i />{d.name}: {params?.laps ? `climb, to its slot on the circle, ${params.laps} lap${params.laps === 1 ? '' : 's'} with the wave, descend, land` : params?.waves ? `climb, to its slot on the line, ${params.waves} waves, descend, land` : `take-off, transit to its slot, then one wave${params?.kind === 'circle' ? ' while orbiting' : ''}`}</li>
          ))}
        </ul>
      </aside>
    </div>
  )
}
