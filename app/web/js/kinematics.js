/**
 * Single source of truth for frontend PiPER X kinematics & Eye-in-Hand transforms.
 * Matches app/core/config.py PIPER_X_MDH and app/services/hand_eye.py identically.
 */

export const PIPER_X_MDH = [
  [0.123, 0.0, 0.0, Math.PI],
  [0.0, 0.0, Math.PI / 2, 0.13578661580515886],
  [0.0, 0.28502999999999995, 0.0, 2.8380798966679794],
  [0.0, 0.27364, 0.0, 0.08063421144213803],
  [0.0, 0.07465999999999999, -Math.PI / 2, Math.PI / 2],
  [0.03526, 0.0, Math.PI / 2, 0.0],
]

export function wrap180(deg) {
  let d = deg
  while (d < -180) d += 360
  while (d > 180) d -= 360
  return d
}

export function mul4(a, b) {
  const out = [new Array(4), new Array(4), new Array(4), new Array(4)]
  for (let i = 0; i < 4; i++) {
    for (let j = 0; j < 4; j++) {
      out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] + a[i][3] * b[3][j]
    }
  }
  return out
}

export function fkTransform(qDeg) {
  let T = [
    [1, 0, 0, 0],
    [0, 1, 0, 0],
    [0, 0, 1, 0],
    [0, 0, 0, 1],
  ]
  for (let k = 0; k < 6; k++) {
    const [d, a, alpha, off] = PIPER_X_MDH[k]
    const th = (Number(qDeg[k]) || 0) * Math.PI / 180 + off
    const ct = Math.cos(th), st = Math.sin(th)
    const ca = Math.cos(alpha), sa = Math.sin(alpha)
    T = mul4(T, [
      [ct, -st, 0, a],
      [st * ca, ct * ca, -sa, -sa * d],
      [st * sa, ct * sa, ca, ca * d],
      [0, 0, 0, 1],
    ])
  }
  return T
}

export function camToBase(qDeg, camXyzMm, cfg) {
  if (!qDeg || qDeg.length < 6 || !camXyzMm || camXyzMm.length !== 3 || !cfg?.flange_to_cam) {
    return null
  }
  const T = fkTransform(qDeg)
  const fc = cfg.flange_to_cam
  const cr = Math.cos((fc.rx_deg || 0) * Math.PI / 180), sr = Math.sin((fc.rx_deg || 0) * Math.PI / 180)
  const cp = Math.cos((fc.ry_deg || 0) * Math.PI / 180), sp = Math.sin((fc.ry_deg || 0) * Math.PI / 180)
  const cy = Math.cos((fc.rz_deg || 0) * Math.PI / 180), sy = Math.sin((fc.rz_deg || 0) * Math.PI / 180)
  const Tfc = [
    [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, (fc.x_mm || 0) / 1000],
    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, (fc.y_mm || 0) / 1000],
    [-sp, cp * sr, cp * cr, (fc.z_mm || 0) / 1000],
    [0, 0, 0, 1],
  ]
  const Tbc = mul4(T, Tfc)
  const px = camXyzMm[0] / 1000, py = camXyzMm[1] / 1000, pz = camXyzMm[2] / 1000
  return [
    +((Tbc[0][0] * px + Tbc[0][1] * py + Tbc[0][2] * pz + Tbc[0][3]) * 1000).toFixed(1),
    +((Tbc[1][0] * px + Tbc[1][1] * py + Tbc[1][2] * pz + Tbc[1][3]) * 1000).toFixed(1),
    +((Tbc[2][0] * px + Tbc[2][1] * py + Tbc[2][2] * pz + Tbc[2][3]) * 1000).toFixed(1),
  ]
}

/**
 * Compute 1:1 pixel-accurate world-space target pan delta [dtx, dty, dtz]
 * for a Three.js Y-up OrthographicCamera orbiting at spherical angles (theta, phi).
 */
export function computeOrbitPanDelta(dxPx, dyPx, viewHeightPx, frustumHalfH, theta, phi) {
  if (!viewHeightPx || viewHeightPx <= 0 || !frustumHalfH || frustumHalfH <= 0) {
    return [0, 0, 0]
  }
  const unitsPerPx = (2 * frustumHalfH) / viewHeightPx
  const sinT = Math.sin(theta), cosT = Math.cos(theta)
  const sinP = Math.sin(phi), cosP = Math.cos(phi)
  const rightX = cosT, rightZ = -sinT
  const upX = -sinT * sinP, upY = cosP, upZ = -cosT * sinP
  return [
    (-dxPx * rightX + dyPx * upX) * unitsPerPx,
    dyPx * upY * unitsPerPx,
    (-dxPx * rightZ + dyPx * upZ) * unitsPerPx,
  ]
}
