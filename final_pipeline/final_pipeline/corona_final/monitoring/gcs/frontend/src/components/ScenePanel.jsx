import { useState } from 'react'
import Scene3D, { PRESETS } from '../visualizations/Scene3D.jsx'

export default function ScenePanel({ title, snap, cfg, trails, clearTrails, initial = {}, zoom = 1.3, toggles = ['planned', 'actual', 'targets', 'shadow', 'distances'], className = '', children }) {
  const [view, setView] = useState({ ...PRESETS.iso, zoom })
  const [show, setShow] = useState({ planned: true, actual: true, targets: true, shadow: true, distances: true, ...initial })
  const labels = { planned: 'Planned', actual: 'Flown', targets: 'Targets', shadow: 'Shadow', distances: 'Distances' }
  return (
    <section className={`panel scene-panel ${className}`} aria-label={title}>
      <header className="ph">
        <h2>{title}</h2>
        <span className="seg" role="group" aria-label="View">
          {[['iso', '3D'], ['top', 'Top'], ['front', 'Front'], ['side', 'Side']].map(([k, label]) => (
            <button key={k} onClick={() => setView({ ...PRESETS[k], zoom })}>{label}</button>
          ))}
        </span>
      </header>
      <div className="scene-body">
        <Scene3D smooth={snap.source === 'gazebo' || snap.source === 'sim'} arena={cfg.arena} drones={snap.drones} mission={snap.mission} trails={trails} view={view} setView={setView} show={show} sep={cfg.thresholds?.collision} />
        {children}
      </div>
      <footer className="scene-foot">
        {toggles.map((k) => (
          <label key={k}><input type="checkbox" checked={show[k]} onChange={(e) => setShow((s) => ({ ...s, [k]: e.target.checked }))} /> {labels[k]}</label>
        ))}
        {clearTrails && toggles.includes('actual') && <button className="btn ghost sm" onClick={clearTrails}>Clear trails</button>}
        <span className="hint scene-hint">Drag to rotate, pinch or scroll to zoom</span>
      </footer>
    </section>
  )
}
