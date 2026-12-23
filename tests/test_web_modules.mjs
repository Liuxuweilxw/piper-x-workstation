import test from 'node:test'
import assert from 'node:assert/strict'

import { PIPER_X_MDH, fkTransform, camToBase, wrap180, computeOrbitPanDelta } from '../app/web/js/kinematics.js'
import { detect, getLayoutsForStreams } from '../app/web/vision.js'

test('wrap180 normalizes angles into [-180, 180]', () => {
  assert.equal(wrap180(0), 0)
  assert.equal(wrap180(190), -170)
  assert.equal(wrap180(-200), 160)
  assert.equal(wrap180(540), 180)
})

test('fkTransform zero pose matches PiPER X physical forward-pointing flange', () => {
  assert.equal(PIPER_X_MDH.length, 6)
  const T = fkTransform([0, 0, 0, 0, 0, 0])
  // +X6 points right [0, -1, 0], +Z6 points forward [+0.996, 0, +0.087]
  assert.ok(Math.abs(T[0][0]) < 1e-6)
  assert.ok(Math.abs(T[1][0] - (-1)) < 1e-6)
  assert.ok(T[0][2] > 0.99)
  assert.ok(T[2][3] > 0.15)
})

test('camToBase transforms optical point identically to Python services.hand_eye.cam_to_base', () => {
  const cfg = {
    flange_to_cam: { x_mm: 0, y_mm: -65, z_mm: 35, rx_deg: -15, ry_deg: 0, rz_deg: 0 },
  }
  const base = camToBase([0, 50, -68, 10, 0, 0], [0, 0, 300], cfg)
  assert.equal(base.length, 3)
  assert.ok(Math.abs(base[0] - 516.9) < 0.15, `expected X=516.9, got ${base[0]}`)
  assert.ok(Math.abs(base[1] - 0.0) < 0.15, `expected Y=0.0, got ${base[1]}`)
  assert.ok(Math.abs(base[2] - 576.3) < 0.15, `expected Z=576.3, got ${base[2]}`)
  assert.equal(camToBase(null, [0, 0, 300], cfg), null)
})

test('getLayoutsForStreams returns context-aware layouts for 1, 2, and 3 streams', () => {
  assert.deepEqual(
    getLayoutsForStreams({ rgb: true }).map(x => x.id),
    ['single'],
  )
  assert.deepEqual(
    getLayoutsForStreams({ rgb: true, depth: true }).map(x => x.id),
    ['split-h', 'split-v', 'overlay'],
  )
  assert.deepEqual(
    getLayoutsForStreams({ depth: true, ir: true }).map(x => x.id),
    ['split-h', 'split-v'],
  )
  assert.deepEqual(
    getLayoutsForStreams({ rgb: true, depth: true, ir: true }).map(x => x.id),
    ['tri-hero', 'tri-cols', 'tri-top', 'tri-overlay'],
  )
})

test('detect finds largest 4-connected colored region centroid', () => {
  const w = 20, h = 20
  const rgba = new Uint8ClampedArray(w * h * 4)
  for (let y = 6; y < 14; y++) {
    for (let x = 8; x < 16; x++) {
      const idx = (y * w + x) * 4
      rgba[idx] = 220
      rgba[idx + 1] = 30
      rgba[idx + 2] = 30
      rgba[idx + 3] = 255
    }
  }
  const blob = detect(rgba, w, h, [220, 30, 30], 20)
  assert.ok(blob)
  assert.equal(blob.left, 8)
  assert.equal(blob.top, 6)
  assert.equal(blob.width, 8)
  assert.equal(blob.height, 8)
  assert.equal(blob.x, 12)
  assert.equal(blob.y, 10)
})

test('computeOrbitPanDelta gives 1:1 pixel-accurate orthographic screen pan', () => {
  // At theta=0, phi=0 (looking from +Z toward origin, +X right, +Y up):
  // viewHeight=360 px, frustumHalfH=3.6 => 2*3.6 / 360 = 0.02 world units/px
  // Dragging 50 px right (dx=+50) shifts camera target -1.0 along X; dragging 25 px down (dy=+25) shifts target +0.5 along Y
  const [dx0, dy0, dz0] = computeOrbitPanDelta(50, 25, 360, 3.6, 0, 0)
  assert.ok(Math.abs(dx0 - (-1.0)) < 1e-9)
  assert.ok(Math.abs(dy0 - 0.5) < 1e-9)
  assert.ok(Math.abs(dz0) < 1e-9)

  // At theta=PI/2, phi=0 (looking from +X toward origin, screen-right is -Z):
  // Dragging 50 px right shifts target +1.0 along Z
  const [dx90, dy90, dz90] = computeOrbitPanDelta(50, 0, 360, 3.6, Math.PI / 2, 0)
  assert.ok(Math.abs(dx90) < 1e-9)
  assert.ok(Math.abs(dy90) < 1e-9)
  assert.ok(Math.abs(dz90 - 1.0) < 1e-9)
})
