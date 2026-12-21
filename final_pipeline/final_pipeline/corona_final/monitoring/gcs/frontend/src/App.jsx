import { useCallback, useState } from 'react'
import Rail from './components/Rail.jsx'
import StatusStrip from './components/StatusStrip.jsx'
import Login from './pages/Login.jsx'
import FlightView from './pages/FlightView.jsx'
import DronesView from './pages/DronesView.jsx'
import PlanView from './pages/PlanView.jsx'
import Diagnostics from './pages/Diagnostics.jsx'
import RunsView from './pages/RunsView.jsx'
import { loadSession, saveSession } from './services/api.js'
import { useGcs } from './services/useGcs.js'
import { useMissionConfig } from './services/missionRules.js'

const FIXED = { live: 'real', net: 'real' }
const TABS = ['live', 'sim', 'drones', 'plan', 'runs', 'net']

function Console({ session, onLogout }) {
  const [tab, setTab] = useState(() => { try { const t = localStorage.getItem('gcs_tab'); return TABS.includes(t) ? t : 'sim' } catch { return 'sim' } })
  const [fleet, setFleet] = useState(() => { try { return localStorage.getItem('gcs_fleet') || 'sim' } catch { return 'sim' } })
  const pick = (t) => { setTab(t); try { localStorage.setItem('gcs_tab', t) } catch {  } }
  const pickFleet = (f) => { setFleet(f); try { localStorage.setItem('gcs_fleet', f) } catch {  } }
  const [engine, setEngine] = useState(() => { try { return localStorage.getItem('gcs_engine2') || 'gazebo' } catch { return 'gazebo' } })
  const pickEngine = (e) => { setEngine(e); try { localStorage.setItem('gcs_engine2', e) } catch {  } }
  const source = tab === 'sim' ? engine : FIXED[tab] || fleet
  const { conn, snap, cfg, events, trails, clearTrails } = useGcs(session.token, onLogout, source)
  const mission = useMissionConfig(session.token)
  const ready = snap && cfg && snap.source === source

  return (
    <div className="app shell2">
      <Rail tab={tab} setTab={pick} alertsCount={tab === 'net' ? snap?.alerts?.length || 0 : 0} session={session} onLogout={onLogout} />
      <div className="shell-main">
        <StatusStrip tab={tab} source={source} fleet={FIXED[tab] || tab === 'sim' ? null : fleet} setFleet={pickFleet}
          engine={tab === 'sim' ? engine : null} setEngine={pickEngine} snap={ready ? snap : null} cfg={cfg} conn={conn} session={session} />
        <main className="stage">
          {!ready && tab !== 'runs' && <div className="boot"><b>{conn === 'open' ? 'Waiting for first telemetry…' : 'Connecting to the GCS backend…'}</b><span>If this takes more than a few seconds, check that the backend is running.</span></div>}
          {ready && (tab === 'live' || tab === 'sim') && <FlightView key={source} source={source} snap={snap} cfg={cfg} trails={trails} clearTrails={clearTrails} session={session} mission={mission} />}
          {ready && tab === 'drones' && <DronesView onFleet={mission.reload} snap={snap} session={session} source={source} />}
          {ready && tab === 'plan' && <PlanView snap={snap} cfg={cfg} />}
          {tab === 'runs' && <RunsView token={session.token} />}
          {ready && tab === 'net' && <Diagnostics snap={snap} cfg={cfg} events={events} token={session.token} />}
        </main>
      </div>
    </div>
  )
}

export default function App() {
  const [session, setSession] = useState(loadSession)
  const logout = useCallback(() => { saveSession(null); setSession(null) }, [])
  const login = (s) => { saveSession(s); setSession(s) }
  return session ? <Console session={session} onLogout={logout} /> : <Login onLogin={login} />
}
