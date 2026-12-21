import { useState } from 'react'
import { login } from '../services/api.js'
import { IconEye, IconEyeOff, IconLock, IconUser } from '../components/icons.jsx'

export default function Login({ onLogin }) {
  const [u, setU] = useState('')
  const [p, setP] = useState('')
  const [show, setShow] = useState(false)
  const [err, setErr] = useState('')
  const [busy, setBusy] = useState(false)

  const submit = async (e) => {
    e.preventDefault()
    setBusy(true); setErr('')
    try { onLogin(await login(u, p)) } catch (x) { setErr(x.message); setBusy(false) }
  }

  return (
    <main className="login">
      <div className="login-art" aria-hidden="true">
        <svg viewBox="-200 -200 400 400">
          <g className="rings">{[60, 120, 180].map((r) => <circle key={r} r={r} />)}</g>
          <g className="cross"><path d="M-190 0H190M0-190V190" /></g>
          <g className="sweep"><path d="M0 0L180 0A180 180 0 0 0 150-100z" /></g>
          {[[-70, -40, '#4cc9f0'], [60, -90, '#a78bfa'], [90, 50, '#f472b6'], [-50, 85, '#e3c9a0']].map(([x, y, c], i) => (
            <g key={i} transform={`translate(${x},${y})`} className="blip" style={{ animationDelay: `${i * 0.9}s` }}>
              <circle r="5" fill={c} /><circle r="12" fill="none" stroke={c} strokeOpacity=".5" />
            </g>
          ))}
        </svg>
      </div>
      <form className="login-card" onSubmit={submit}>
        <h1>Pluto GCS</h1>
        <p>Sign in to monitor the swarm. Signing in never arms a drone.</p>
        <label>
          Username
          <span className="field"><IconUser width={16} height={16} />
            <input value={u} onChange={(e) => setU(e.target.value)} autoComplete="username" autoFocus required />
          </span>
        </label>
        <label>
          Password
          <span className="field"><IconLock width={16} height={16} />
            <input type={show ? 'text' : 'password'} value={p} onChange={(e) => setP(e.target.value)} autoComplete="current-password" required />
            <button type="button" className="eye" onClick={() => setShow((s) => !s)} aria-label={show ? 'Hide password' : 'Show password'}>
              {show ? <IconEyeOff width={16} height={16} /> : <IconEye width={16} height={16} />}
            </button>
          </span>
        </label>
        {err && <div className="errbox" role="alert">{err}</div>}
        <button className="btn primary" disabled={busy}>{busy ? 'Signing in…' : 'Sign in'}</button>
      </form>
    </main>
  )
}
