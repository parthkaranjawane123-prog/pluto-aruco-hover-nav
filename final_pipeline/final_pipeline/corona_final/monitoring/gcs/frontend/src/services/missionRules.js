import { useCallback, useEffect, useState } from 'react'
import { getMissionConfig } from './api.js'


export function rangesFor(n, g) {
  const rMin = n > 1 ? g.min_spacing_m / (2 * Math.sin(Math.PI / n)) : 0.1
  return {
    spacingMax: n > 1 ? +(g.width_m / (n - 1)).toFixed(2) : 5,
    radiusMin: +Math.max(0.1, rMin).toFixed(2),
    radiusMax: +g.half_m.toFixed(2),
    heightMin: +(g.floor_m + 0.05).toFixed(2),
    heightMax: +g.zmax_m.toFixed(2),
  }
}

export function checkMission(c, g, total) {
  const e = {}
  if (!g || !c || !total) return e
  const n = c.drones
  if (!Number.isInteger(n) || n < 1 || n > total) e.drones = total < 10 && n > total
    ? `Only ${total} drones are configured for this fleet ( fleet.yaml ). Choose 1 to ${total}.`
    : `Choose 1 to ${total} drones.`
  for (const k of ['spacing_m', 'radius_m', 'height_m', 'amplitude_m', 'period_s', 'speed_mps']) if (!Number.isFinite(c[k])) e[k] = 'Enter a number.'
  if (Object.keys(e).length) return e
  const r = rangesFor(n, g)
  const min = g.min_spacing_m
  if (c.kind === 'line') {
    if (c.spacing_m < min) e.spacing_m = `Spacing must be at least ${Math.round(min * 100)} cm.`
    else if (n > 1 && c.spacing_m > r.spacingMax) e.spacing_m = `${n} drones at this spacing do not fit the arena: use at most ${r.spacingMax.toFixed(2)} m.`
  } else {
    const chord = n > 1 ? 2 * c.radius_m * Math.sin(Math.PI / n) : 1
    if (chord < min) e.radius_m = `Neighbours would be ${Math.round(chord * 100)} cm apart; the minimum is ${Math.round(min * 100)} cm. Use at least ${r.radiusMin.toFixed(2)} m.`
    else if (c.radius_m > r.radiusMax) e.radius_m = `The circle does not fit the arena: use at most ${r.radiusMax.toFixed(2)} m.`
  }
  if (c.height_m < r.heightMin || c.height_m > r.heightMax) e.height_m = `Height must be between ${r.heightMin.toFixed(2)} and ${r.heightMax.toFixed(2)} m.`
  else if (c.amplitude_m < 0) e.amplitude_m = 'Amplitude cannot be negative.'
  else if (c.height_m - c.amplitude_m < g.floor_m) e.amplitude_m = `The wave would come within ${Math.round(g.floor_m * 100)} cm of the floor: lower the amplitude or raise the height.`
  else if (c.height_m + c.amplitude_m > r.heightMax) e.amplitude_m = `The wave would go above ${r.heightMax.toFixed(2)} m: lower the amplitude or the height.`
  for (const k of ['period_s', 'speed_mps']) {
    const [lo, hi] = g[k]
    if (c[k] < lo || c[k] > hi) e[k] = `Must be between ${lo} and ${hi}.`
  }
  if (c.kind === 'line' && g.vz_max_mps && !e.period_s && !e.amplitude_m) {
    const vz = c.amplitude_m * 2 * Math.PI / c.period_s
    if (vz > g.vz_max_mps) e.period_s = `The wave would climb and sink at ${vz.toFixed(2)} m/s, the drones manage ${g.vz_max_mps.toFixed(2)}: use a period of at least ${(Math.ceil(c.amplitude_m * 2 * Math.PI / g.vz_max_mps * 10) / 10).toFixed(1)} s or a smaller amplitude.`
  }
  return e
}

export const missionValid = (c, g, total) => !!c && !!g && Object.keys(checkMission(c, g, total)).length === 0

export function useMissionConfig(token) {
  const [cfg, setCfg] = useState(null)
  const [def, setDef] = useState(null)
  const [geo, setGeo] = useState(null)
  const [totals, setTotals] = useState(null)
  const [loadErr, setLoadErr] = useState('')
  const load = useCallback(async () => {
    try {
      const r = await getMissionConfig(token)
      setDef(r.default); setGeo(r.geometry); setTotals(r.totals)
      setCfg((c) => c || r.default)
    } catch (e) { setLoadErr(e.message) }
  }, [token])
  useEffect(() => { load() }, [load])
  return { cfg, setCfg, def, setDef, geo, totals, loadErr, reload: load }
}
