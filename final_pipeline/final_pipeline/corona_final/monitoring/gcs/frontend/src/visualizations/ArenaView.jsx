import { useMemo } from 'react'

const S = 100
const PAD = 26

export default function ArenaView({ arena, drones, mission, trails, mode = 'live', showTrails = true, showTargets = true, collisions = [], focus = null, variant = '' }) {
  const dim = (id) => (focus != null && id !== focus ? ' dim' : '')
  const { x_min, x_max, y_min, y_max } = arena
  const W = (x_max - x_min) * S, H = (y_max - y_min) * S
  const sx = (x) => (x - x_min) * S
  const sy = (y) => (y_max - y) * S
  const planned = mission?.planned || {}
  const activeIds = mission?.active_drones?.length ? mission.active_drones : drones.map((d) => d.id)

  const gridX = useMemo(() => { const a = []; for (let x = Math.ceil(x_min * 2) / 2; x <= x_max + 1e-6; x += 0.5) a.push(+x.toFixed(2)); return a }, [x_min, x_max])
  const gridY = useMemo(() => { const a = []; for (let y = Math.ceil(y_min * 2) / 2; y <= y_max + 1e-6; y += 0.5) a.push(+y.toFixed(2)); return a }, [y_min, y_max])
  const path = (pts) => pts.map((p, i) => `${i ? 'L' : 'M'}${sx(p[0]).toFixed(1)},${sy(p[1]).toFixed(1)}`).join(' ')
  const byId = Object.fromEntries(drones.map((d) => [d.id, d]))

  return (
    <svg className={`arena ${variant}`} viewBox={`${-PAD} ${-PAD} ${W + PAD * 2} ${H + PAD * 2}`} preserveAspectRatio="xMidYMid meet" role="img"
      aria-label={mode === 'planned' ? 'Planned trajectories' : mode === 'actual' ? 'Actual paths' : 'Top-down arena view'}>
      <defs>
        <marker id={`arr-${mode}`} viewBox="0 0 10 10" refX="6" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse"><path d="M0 0L10 5L0 10z" fill="context-stroke" /></marker>
      </defs>
      <rect x="0" y="0" width={W} height={H} className="a-floor" />
      {gridX.map((x) => <line key={'x' + x} x1={sx(x)} x2={sx(x)} y1="0" y2={H} className={Number.isInteger(x) ? 'a-grid major' : 'a-grid'} />)}
      {gridY.map((y) => <line key={'y' + y} y1={sy(y)} y2={sy(y)} x1="0" x2={W} className={Number.isInteger(y) ? 'a-grid major' : 'a-grid'} />)}
      {gridX.filter(Number.isInteger).map((x) => <text key={'tx' + x} x={sx(x)} y={H + 17} className="a-tick" textAnchor="middle">{x} m</text>)}
      {gridY.filter(Number.isInteger).map((y) => <text key={'ty' + y} x="-8" y={sy(y) + 4} className="a-tick" textAnchor="end">{y}</text>)}
      <rect x="0" y="0" width={W} height={H} className="a-frame" />
      {(arena.home || []).map(([hx, hy], i) => (
        <g key={i} transform={`translate(${sx(hx)},${sy(hy)})`}><rect x="-14" y="-14" width="28" height="28" rx="4" className="a-home" /><text y="4" textAnchor="middle" className="a-homet">H</text></g>
      ))}

      {(mode === 'planned' || mode === 'actual') && drones.map((d) => {
        const p = planned[String(d.id)]
        if (!p || p.length < 2 || !activeIds.includes(d.id)) return null
        const wp = mission?.waypoint?.[String(d.id)]
        return (
          <g key={'p' + d.id} className={(mode === 'actual' ? 'plan ghost' : 'plan') + dim(d.id)} style={{ color: d.color }}>
            <path d={path(p)} className="plan-line" markerEnd={mode === 'planned' ? `url(#arr-${mode})` : undefined} />
            {mode === 'planned' && p.length <= 8 && p.map((q, i) => <circle key={i} cx={sx(q[0])} cy={sy(q[1])} r={i === wp ? 6 : 3.4} className={i === wp ? 'wp next' : 'wp'} />)}
          </g>
        )
      })}

      {mode !== 'planned' && showTrails && drones.map((d) => {
        const t = trails?.[d.id]
        if (!t || t.length < 2) return null
        return <path key={'t' + d.id} d={path(t)} className={`trail ${mode}${dim(d.id)}`} style={{ stroke: d.color }} />
      })}

      {collisions.map((c) => {
        const a = byId[c.a]?.pose, b = byId[c.b]?.pose
        if (!a || !b) return null
        return <g key={c.a + '-' + c.b} className={`col ${c.level}`}>
          <line x1={sx(a.x)} y1={sy(a.y)} x2={sx(b.x)} y2={sy(b.y)} />
          <text x={(sx(a.x) + sx(b.x)) / 2 + 8} y={(sy(a.y) + sy(b.y)) / 2 - 8}>{c.dist} m</text>
        </g>
      })}

      {mode !== 'planned' && showTargets && drones.map((d) => d.target && d.armed && activeIds.includes(d.id) && (
        <g key={'g' + d.id} transform={`translate(${sx(d.target.x)},${sy(d.target.y)})`} className="target" style={{ color: d.color }}>
          <circle r="9" /><path d="M-13 0h6M7 0h6M0-13v6M0 7v6" />
        </g>
      ))}

      {drones.map((d) => {
        if (!d.pose) return null
        const lost = d.camera.state !== 'in_view'
        const out = !activeIds.includes(d.id)
        const tone = d.status === 'FAILSAFE' || d.status === 'OFFLINE' ? 'err' : ''
        const x = sx(Math.max(x_min, Math.min(x_max, d.pose.x))), y = sy(Math.max(y_min, Math.min(y_max, d.pose.y)))
        return (
          <g key={d.id} transform={`translate(${x},${y})`} className={`drone ${lost ? 'lost' : ''} ${out ? 'dropped' : ''} ${tone}${dim(d.id)}`} style={{ '--c': out ? '#7d807a' : d.color }}>
            <title>{`${d.name} · x ${d.pose.x.toFixed(2)} y ${d.pose.y.toFixed(2)} z ${d.pose.z.toFixed(2)} m`}</title>
            {mode === 'live' && (
              <g className="tag" transform="translate(0,-34)">
                <rect x="-19" y="-11" width="38" height="16" rx="3" className={lost ? 'tag-box lost' : 'tag-box'} />
                <text y="1" textAnchor="middle">{d.tag_id == null ? (lost ? `${d.name} lost` : d.name) : lost ? `#${d.tag_id} lost` : `ID ${d.tag_id}`}</text>
              </g>
            )}
            {lost && <circle r="26" className="lost-ring" />}
            <g transform={`rotate(${-(d.pose.yaw || 0)})`}>
              {mode === 'live' && <rect x="-12" y="-12" width="24" height="24" rx="2" className={lost ? 'tagdet lost' : 'tagdet'} />}
              <path d="M-12-12L12 12M12-12L-12 12" className="arm" />
              {[[-12, -12], [12, -12], [-12, 12], [12, 12]].map(([a, b], i) => <circle key={i} cx={a} cy={b} r="6.5" className="rotor" />)}
              <circle r="8.5" className="hub" />
              <path d="M17 0L9.5-5.5V5.5z" className="nose" />
            </g>
            <text y="4" textAnchor="middle" className="did">{d.id}</text>
          </g>
        )
      })}
    </svg>
  )
}
