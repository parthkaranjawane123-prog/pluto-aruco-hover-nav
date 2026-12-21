const KEY = 'pluto_gcs_session'

export function loadSession() {
  try { return JSON.parse(sessionStorage.getItem(KEY)) } catch { return null }
}
export function saveSession(s) {
  try { s ? sessionStorage.setItem(KEY, JSON.stringify(s)) : sessionStorage.removeItem(KEY) } catch {  }
}

async function request(path, { method = 'GET', body, token } = {}) {
  const res = await fetch(path, {
    method,
    headers: { 'content-type': 'application/json', ...(token ? { authorization: `Bearer ${token}` } : {}) },
    body: body ? JSON.stringify(body) : undefined,
  })
  const data = await res.json().catch(() => ({}))
  if (!res.ok) {
    const d = data.detail
    const err = new Error(typeof d === 'string' ? d : d?.message || `Request failed (${res.status})`)
    err.status = res.status
    err.fields = typeof d === 'object' && d ? d.errors || {} : {}
    err.data = typeof d === 'object' && d ? d : null
    throw err
  }
  return data
}

export const login = (username, password) => request('/api/login', { method: 'POST', body: { username, password } })
export const getSystem = (token) => request('/api/system', { token })
export const sendCommand = (token, body) => request('/api/command', { method: 'POST', body, token })
export const getMissionConfig = (token) => request('/api/mission-config', { token })
export const saveMissionDefault = (token, cfg) => request('/api/mission-config/default', { method: 'PUT', body: cfg, token })
export const restartSim = (token) => request('/api/sim/restart', { method: 'POST', token })
export const connectDrones = (token, source = 'real') => request(`/api/drones/connect?source=${source}`, { method: 'POST', token })
export const disconnectDrones = (token, source = 'real') => request(`/api/drones/disconnect?source=${source}`, { method: 'POST', token })
export const getGazeboStatus = (token) => request('/api/gazebo/status', { token })
export const launchGazebo = (token, drones) => request('/api/gazebo/launch', { method: 'POST', body: { drones }, token })
export const stopGazebo = (token) => request('/api/gazebo/stop', { method: 'POST', token })
export const cameraStart = (token, restart = false) => request(`/api/camera/start?restart=${restart ? 1 : 0}`, { method: 'POST', token })
export const getFleet = (token) => request('/api/fleet', { token })
export const saveFleet = (token, drones) => request('/api/fleet', { method: 'PUT', body: { drones }, token })
export const getMaint = (token, scan = false) => request(`/api/maint/status?scan=${scan ? 1 : 0}`, { token })
export async function uploadFirmware(token, file) {
  const res = await fetch(`/api/maint/firmware?name=${encodeURIComponent(file.name)}`, {
    method: 'POST', body: file, headers: { 'content-type': 'application/octet-stream', authorization: `Bearer ${token}` },
  })
  const d = await res.json().catch(() => ({}))
  if (!res.ok) throw new Error(typeof d.detail === 'string' ? d.detail : `Upload failed (${res.status})`)
  return d
}
export const maintFlash = (token, drones, firmware = null) => request('/api/maint/flash', { method: 'POST', body: { drones, confirm: 'FLASH', firmware }, token })
export const maintCalibrate = (token, drone, kind) => request('/api/maint/calibrate', { method: 'POST', body: { drone, kind }, token })

export const cameraStatus = (token) => request("/api/camera/status", { token })
export const getRuns = (token) => request('/api/runs', { token })
export const getRunReport = (token, id) => request(`/api/runs/report?id=${encodeURIComponent(id)}`, { token })
