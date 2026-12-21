export function interpolatePose(from, to, fraction) {
  if (!from || !to || Math.hypot(to.x - from.x, to.y - from.y, to.z - from.z) > 0.5) return to
  const t = Math.max(0, Math.min(1, fraction))
  return { ...to, x: from.x + (to.x - from.x) * t,
    y: from.y + (to.y - from.y) * t, z: from.z + (to.z - from.z) * t }
}
