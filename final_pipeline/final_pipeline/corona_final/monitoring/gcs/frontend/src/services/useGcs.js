import { useCallback, useEffect, useRef, useState } from 'react'

export function useGcs(token, onAuthError, source = 'real') {
  const [conn, setConn] = useState('connecting')
  const [snap, setSnap] = useState(null)
  const [cfg, setCfg] = useState(null)
  const [events, setEvents] = useState([])
  const trails = useRef({})
  const missionName = useRef(null)
  const retry = useRef(0)

  const clearTrails = useCallback(() => { trails.current = {} }, [])

  useEffect(() => {
    let ws, timer, closed = false

    setSnap(null); setCfg(null); setEvents([]); trails.current = {}; missionName.current = null
    const open = () => {
      setConn('connecting')
      const proto = location.protocol === 'https:' ? 'wss' : 'ws'
      ws = new WebSocket(`${proto}://${location.host}/ws?token=${encodeURIComponent(token)}&source=${source}`)
      ws.onopen = () => { retry.current = 0; setConn('open') }
      ws.onmessage = (e) => {
        const m = JSON.parse(e.data)
        if (m.type === 'init') {
          setCfg(m.config)
          setEvents(m.events)
          trails.current = Object.fromEntries(Object.entries(m.trails).map(([k, v]) => [k, v.slice()]))
        } else if (m.type === 'event') {
          setEvents((ev) => [...ev.slice(-299), m.event])
        } else if (m.type === 'snapshot') {
          if (missionName.current !== m.mission.name) {
            if (missionName.current !== null) trails.current = {}
            missionName.current = m.mission.name
          }
          for (const d of m.drones) {
            if (d.pose && d.camera.state === 'in_view') {
              const t = (trails.current[d.id] ||= [])
              const l = t[t.length - 1]
              const z = d.pose.z || 0
              if (!l || Math.hypot(l[0] - d.pose.x, l[1] - d.pose.y, (l[2] || 0) - z) > 0.01) {
                t.push([d.pose.x, d.pose.y, z])
                if (t.length > 600) t.shift()
              }
            }
          }
          setSnap(m)
        }
      }
      ws.onclose = (e) => {
        if (closed) return
        if (e.code === 4401) { onAuthError?.(); return }
        setConn('closed')
        timer = setTimeout(open, Math.min(5000, 500 * 2 ** retry.current++))
      }
      ws.onerror = () => ws.close()
    }
    open()
    return () => { closed = true; clearTimeout(timer); ws?.close() }
  }, [token, onAuthError, source])

  return { conn, snap, cfg, events, trails: trails.current, clearTrails }
}
