import test from 'node:test'
import assert from 'node:assert/strict'
import { interpolatePose } from '../src/visualizations/interpolate.js'

test('display moves between samples without overshoot or mutating telemetry', () => {
  const a = Object.freeze({ x: 0, y: 0, z: 1 })
  const b = Object.freeze({ x: .2, y: 0, z: 1.2 })
  assert.deepEqual(interpolatePose(a, b, .5), { x: .1, y: 0, z: 1.1 })
  assert.deepEqual(interpolatePose(a, b, 2), b)
  assert.deepEqual(interpolatePose(a, b, -1), a)
})
test('initial poses and resets are displayed immediately', () => {
  const b = { x: 2, y: 0, z: 1 }
  assert.equal(interpolatePose(null, b, 0), b)
  assert.equal(interpolatePose({ x: 0, y: 0, z: 0 }, b, .5), b)
})
