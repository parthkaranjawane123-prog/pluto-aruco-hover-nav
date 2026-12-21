import CameraFeed from '../components/CameraFeed.jsx'
import MissionTimer from '../components/MissionTimer.jsx'
import ScenePanel from '../components/ScenePanel.jsx'
import SwarmControls from '../components/SwarmControls.jsx'

export default function FlightView({ source, snap, cfg, trails, clearTrails, session, mission }) {
  return (
    <div className={`page fv fv-${source}`}>
      <ScenePanel title={{ sim: 'Simulation', gazebo: 'Gazebo', real: '3D view' }[source]} snap={snap} cfg={cfg} trails={trails} clearTrails={clearTrails} className="fv-scene">
        <MissionTimer timer={snap.mission?.timer} />
      </ScenePanel>
      <CameraFeed snap={snap} cfg={cfg} token={session.token} source={source} title={{ sim: 'Simulated camera', gazebo: 'Gazebo camera', real: 'Overhead camera' }[source]} className="fv-cam" />
      <SwarmControls source={source} snap={snap} cfg={cfg} session={session} mission={mission} />
    </div>
  )
}
