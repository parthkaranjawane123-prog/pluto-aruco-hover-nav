import { useEffect, useState } from 'react'
import { cameraStart, cameraStatus } from '../services/api.js'

export default function CameraFeed({ snap, cfg, token, source, title = 'Overhead camera', className = '' }) {
  const [feedStarted, setFeedStarted] = useState(false)
  const [editing, setEditing] = useState(true)
  const [cam, setCam] = useState({ busy: false, err: '' })
  const startCam = async (restart) => {
    if (restart) { setFeedStarted(false); setEditing(true); setAppliedUrl(''); setVideoFailed(false); setVideoMessage(''); return }
    setCam({ busy: restart ? 'restart' : 'start', err: '' })
    try { await cameraStart(token, restart); setCam({ busy: false, err: '' }) } catch (e) { setCam({ busy: false, err: e.message }) }
  }
  useEffect(() => { if (source === 'real') startCam(false) }, [source, token])
  const [relay, setRelay] = useState({})
  useEffect(() => {
    if (source !== 'real') return
    let active = true
    const update = () => cameraStatus(token).then((s) => { if (active) setRelay(s.relay || {}) }).catch(() => {})
    update()
    const timer = setInterval(update, 2000)
    return () => { active = false; clearInterval(timer) }
  }, [source, token])
  const [videoUrl, setVideoUrl] = useState(cfg.phone_video_url || '')
  const [appliedUrl, setAppliedUrl] = useState(cfg.phone_video_url || '')
  const [videoMessage, setVideoMessage] = useState('')
  useEffect(() => { setVideoUrl(cfg.phone_video_url || ''); setAppliedUrl(cfg.phone_video_url || '') }, [cfg.phone_video_url])
  const applyVideo = async (event) => {
    event.preventDefault()
    try {
      const response = await fetch('/api/camera/video', {
        method: 'PUT', headers: { 'Content-Type': 'application/json', Authorization: `Bearer ${token}` },
        body: JSON.stringify({ url: videoUrl })
      })
      const result = await response.json()
      if (!response.ok) throw new Error(result.detail || 'Could not save video address')
      setAppliedUrl(result.url); setVideoUrl(result.url); setVideoFailed(false); setRetry(n => n + 1)
      setEditing(false); setVideoMessage('Video address saved.')
    } catch (error) { setVideoMessage(error.message) }
  }
  const phoneVideo = source === 'real' && !!appliedUrl
  const [videoFailed, setVideoFailed] = useState(false)
  const [retry, setRetry] = useState(0)
  useEffect(() => {
    if (!phoneVideo) return
    const timer = setInterval(() => {
      if (videoFailed) { setVideoFailed(false); setRetry(n => n + 1) }
    }, 3000)
    return () => clearInterval(timer)
  }, [phoneVideo, videoFailed])
  const v = snap.video
  const fresh = v.has_frame && v.age != null && v.age < (cfg.thresholds.video.stale_after_s || 2)
  const seen = snap.drones.filter((d) => d.camera.state === 'in_view').length
  return (
    <section className={`panel camera ${className}`} aria-label={title}>
      <header className="ph">
        <h2>{title}</h2>
        <span className="cam-h-r">
          <span className={`live-tag ${fresh ? 'on' : ''}`} role="status"><i />{phoneVideo ? (videoFailed ? 'Phone video unavailable' : 'Phone video') : fresh ? `Live, ${Math.round(v.fps)} fps, ${seen} of ${snap.drones.length} seen` : cam.busy ? 'Starting camera…' : source === 'real' && seen ? `Poses: ${seen} drones` : 'No signal'}</span>
          {source === 'real' && <button className="btn ghost sm" disabled={!!cam.busy} onClick={() => startCam(true)}>{cam.busy === 'restart' ? 'Restarting…' : 'Restart camera'}</button>}
        </span>
      </header>
      {source === 'real' && !feedStarted && <p style={{ padding: '8px 12px' }}>
        {relay.fresh && relay.ip ? `Shape Cam destination: ${relay.ip}:${relay.port}. ` : 'Enable USB tethering on the phone. '}
        {relay.receiving ? 'Phone packets arriving. ' : 'Waiting for phone packets. '}
        {seen} drone poses visible. Shape Cam supplies poses; the phone preview supplies video.
      </p>}
      {source === 'real' && editing && <form onSubmit={applyVideo} style={{ padding: '8px 12px', display: 'flex', flexWrap: 'wrap', gap: 8 }}>
        <label htmlFor="phone-video-url">Phone video address</label>
        <input id="phone-video-url" type="url" required value={videoUrl} onChange={e => setVideoUrl(e.target.value)} placeholder="http://192.168.0.239:8080/" style={{ flex: 1, minWidth: 220 }} />
        <button className="btn ghost sm" type="submit">Apply</button>
        {videoMessage && <span role="status">{videoMessage}</span>}
      </form>}
      <div className={`cam-body ${phoneVideo ? 'phone-feed' : ''}`}>
        {phoneVideo && !videoFailed
          ? <img src={`/video/stream?source=real&token=${encodeURIComponent(token)}&retry=${retry}`} onLoad={() => { setFeedStarted(true); setEditing(false) }} onError={() => setVideoFailed(true)} alt="Live Shape Cam phone preview" />
          : fresh && source !== 'real'
          ? <img src={`/video/stream?source=${source}&token=${encodeURIComponent(token)}`} alt="Overhead camera with each detected drone and its x, y, z" />
          : <div className="nosig"><b>{source === 'real' && seen ? 'Shape Cam poses connected' : 'No camera video'}</b><span>{cam.err ? cam.err : cam.busy ? 'Starting the phone camera and tag detection ( up to 20 s )…' : v.has_frame ? `Last frame ${v.age?.toFixed(0)} s ago.` : { real: 'Waiting for the camera.', gazebo: 'Connect to Gazebo to see its camera.', sim: 'No frame from the simulator yet.' }[source]}</span></div>}

      </div>
    </section>
  )
}
