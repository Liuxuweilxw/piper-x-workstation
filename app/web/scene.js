import * as T from './three.js'
import { PIPER_X_MDH, computeOrbitPanDelta } from './js/kinematics.js'

export { PIPER_X_MDH }

const RAD = Math.PI / 180

// sRGB -> linear LUT with a small dark-surface visibility floor so matte black CAD bevels stay legible.
const SRGB_TO_LIN = new Float32Array(256)
for (let i = 0; i < 256; i++) {
  const c = i / 255
  const lin = c <= 0.04045 ? c / 12.92 : Math.pow((c + 0.055) / 1.055, 2.4)
  SRGB_TO_LIN[i] = 0.014 + 0.986 * lin
}

export function parsePmh1(buf) {
  if (buf.byteLength < 16) throw new Error('PMH1 buffer too short')
  const view = new DataView(buf)
  const magic = String.fromCharCode(
    view.getUint8(0),
    view.getUint8(1),
    view.getUint8(2),
    view.getUint8(3)
  )
  if (magic !== 'PMH1') throw new Error('Invalid PMH1 magic: ' + magic)
  const vCount = view.getUint32(4, true)
  const iCount = view.getUint32(8, true)
  const flags = view.getUint32(12, true)

  const posOff = 16
  const posBytes = vCount * 12
  const nrmOff = posOff + posBytes
  const nrmBytes = vCount * 3
  const nrmPad = (4 - (nrmBytes % 4)) % 4
  const colOff = nrmOff + nrmBytes + nrmPad
  const colBytes = vCount * 3
  const colPad = (4 - (colBytes % 4)) % 4
  const idxOff = colOff + colBytes + colPad
  const isU32 = (flags & 1) !== 0
  const idxBytes = iCount * (isU32 ? 4 : 2)
  if (idxOff + idxBytes > buf.byteLength) {
    throw new Error('PMH1 buffer truncated')
  }

  const positions = new Float32Array(buf, posOff, vCount * 3)
  const nRaw = new Int8Array(buf, nrmOff, nrmBytes)
  const normals = new Float32Array(vCount * 3)
  for (let i = 0; i < nRaw.length; i++) normals[i] = nRaw[i] / 127

  const cRaw = new Uint8Array(buf, colOff, colBytes)
  const colors = new Float32Array(vCount * 3)
  for (let i = 0; i < cRaw.length; i++) colors[i] = SRGB_TO_LIN[cRaw[i]]

  const indices = isU32
    ? new Uint32Array(buf, idxOff, iCount)
    : new Uint16Array(buf, idxOff, iCount)

  const geo = new T.BufferGeometry()
  geo.setAttribute('position', new T.BufferAttribute(positions, 3))
  geo.setAttribute('normal', new T.BufferAttribute(normals, 3))
  geo.setAttribute('color', new T.BufferAttribute(colors, 3))
  geo.setIndex(new T.BufferAttribute(indices, 1))
  geo.computeBoundingSphere()
  return geo
}

export function createScene() {
  const host = document.getElementById('scene')
  const renderer = new T.WebGLRenderer({ alpha: true, antialias: true })
  renderer.outputColorSpace = T.SRGBColorSpace
  renderer.toneMapping = T.ACESFilmicToneMapping
  renderer.toneMappingExposure = 1.08
  host.append(renderer.domElement)
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2))

  const world = new T.Scene()
  const camera = new T.OrthographicCamera(-4, 4, 3, -3, 0.01, 100)

  const cadMat = new T.MeshStandardMaterial({
    vertexColors: true,
    roughness: 0.44,
    metalness: 0.24,
  })
  const ghostMat = new T.MeshStandardMaterial({
    color: 0x00a8ff,
    emissive: 0x004e8c,
    emissiveIntensity: 0.35,
    roughness: 0.35,
    metalness: 0.1,
    transparent: true,
    opacity: 0.36,
    depthWrite: false,
  })

  // Lightweight fallback materials shown briefly while CAD meshes download
  const fbDark = new T.MeshStandardMaterial({ color: 0x2a2f36, metalness: 0.4, roughness: 0.46 })
  const fbGray = new T.MeshStandardMaterial({ color: 0x565f6a, metalness: 0.45, roughness: 0.4 })
  const accent = new T.MeshStandardMaterial({ color: 0x0067c0, metalness: 0.25, roughness: 0.4 })

  const grp = (parent, x = 0, y = 0, z = 0) => {
    const g = new T.Group()
    g.position.set(x, y, z)
    parent.add(g)
    return g
  }

  // Fixed URDF origin frame (Rz(yaw) * Ry(pitch) * Rx(roll) = Three.js Euler 'ZYX')
  const urdfOrigin = (parent, xyz, rpy) => {
    const g = new T.Group()
    g.position.set(xyz[0], xyz[1], xyz[2])
    g.rotation.set(rpy[0], rpy[1], rpy[2], 'ZYX')
    parent.add(g)
    return g
  }

  const mesh = (parent, geo, m, x = 0, y = 0, z = 0, rx = 0, ry = 0, rz = 0) => {
    const obj = new T.Mesh(geo, m)
    obj.position.set(x, y, z)
    if (rx || ry || rz) obj.rotation.set(rx, ry, rz)
    parent.add(obj)
    return obj
  }

  // Studio lighting tuned for dark anodized gunmetal CAD links in Light & Dark themes
  const hemiLight = new T.HemisphereLight(0xffffff, 0x9aaab8, 1.65)
  world.add(hemiLight)
  const keyLight = new T.DirectionalLight(0xffffff, 2.05)
  keyLight.position.set(5, 8, 6)
  world.add(keyLight)
  const fillLight = new T.DirectionalLight(0xdce8f8, 1.25)
  fillLight.position.set(-6, 4, -4)
  world.add(fillLight)
  const rimLight = new T.DirectionalLight(0xf2f7ff, 1.15)
  rimLight.position.set(2, 3, -6)
  world.add(rimLight)

  // Floor grid (y = 0 in Three.js)
  const floor = new T.GridHelper(16, 32, 0x9ab0c0, 0xc5d3dc)
  floor.material.transparent = true
  floor.material.opacity = 0.55
  world.add(floor)
  world.fog = new T.Fog(0xf7f9fc, 13, 24)

  // Convert robotics Z-up (meters) -> Three.js Y-up (scale 10: 1 unit = 10 cm)
  const robotRoot = grp(world, 0, 0, 0)
  robotRoot.rotation.x = -Math.PI / 2
  robotRoot.scale.setScalar(10)

  // Base footprint ring & +X forward arrow indicator
  const ring = mesh(
    robotRoot,
    new T.RingGeometry(0.088, 0.092, 64),
    new T.MeshBasicMaterial({ color: 0x0067c0, side: T.DoubleSide }),
    0, 0, 0.001
  )
  const fwdArrow = mesh(
    robotRoot,
    new T.ConeGeometry(0.011, 0.024, 3),
    accent,
    0.105, 0, 0.002, 0, 0, -Math.PI / 2
  )
  fwdArrow.scale.set(1, 1, 0.3)

  // Soft contact shadow directly under base
  const sc = document.createElement('canvas')
  sc.width = sc.height = 128
  const sctx = sc.getContext('2d')
  const grad = sctx.createRadialGradient(64, 64, 4, 64, 64, 64)
  grad.addColorStop(0, 'rgba(15,25,35,0.34)')
  grad.addColorStop(1, 'rgba(15,25,35,0)')
  sctx.fillStyle = grad
  sctx.fillRect(0, 0, 128, 128)
  mesh(
    robotRoot,
    new T.PlaneGeometry(0.46, 0.30),
    new T.MeshBasicMaterial({ map: new T.CanvasTexture(sc), transparent: true }),
    -0.05, 0, 0.0008
  )

  // Official URDF kinematic tree (piper_x_with_gripper_description.xacro)
  const baseGroup = grp(robotRoot)
  const j1 = grp(urdfOrigin(baseGroup, [0, 0, 0.123], [0, 0, Math.PI]))
  const j2 = grp(urdfOrigin(j1, [0, 0, 0], [-Math.PI / 2, -3.005806, -Math.PI]))
  const j3 = grp(urdfOrigin(j2, [0.28503, 0, 0], [0, 0, 2.8380798]))
  const j4 = grp(urdfOrigin(j3, [0.27364, 0, 0], [0, 0, 0.0806342]))
  const j5 = grp(urdfOrigin(j4, [0.07466, 0, 0], [-Math.PI / 2, Math.PI / 2, 0]))
  const j6 = grp(urdfOrigin(j5, [0, -0.035, 0], [Math.PI / 2, 0, 0]))
  const joints = [j1, j2, j3, j4, j5, j6]

  const gripperBase = grp(urdfOrigin(j6, [0, 0, 0.0045], [0, 0, Math.PI / 2]))
  // Both gripper fingers translate along local +Z by +0.5 * width_m
  // (gripper_joint2 combines axis=(0,0,-1) with multiplier=-0.5).
  const gripSlide1 = grp(urdfOrigin(gripperBase, [0, 0, 0.138], [Math.PI / 2, 0, 0]))
  const gripSlide2 = grp(urdfOrigin(gripperBase, [0, 0, 0.138], [Math.PI / 2, 0, -Math.PI]))

  // Lightweight fallback placeholders removed individually as each real CAD mesh attaches
  const fallbacks = {}
  const addFallback = (key, parent, geo, m, x = 0, y = 0, z = 0, rx = 0, ry = 0, rz = 0) => {
    const obj = mesh(parent, geo, m, x, y, z, rx, ry, rz)
    fallbacks[key] = obj
  }
  addFallback('base_link', baseGroup, new T.CylinderGeometry(0.04, 0.045, 0.086, 20), fbDark, -0.007, 0, 0.043, Math.PI / 2, 0, 0)
  addFallback('link1', j1, new T.CylinderGeometry(0.034, 0.034, 0.07, 18), fbDark, 0, 0, -0.006, Math.PI / 2, 0, 0)
  addFallback('link2', j2, new T.BoxGeometry(0.285, 0.04, 0.044), fbGray, 0.142, 0, 0)
  addFallback('link3', j3, new T.BoxGeometry(0.274, 0.036, 0.038), fbGray, 0.137, 0, 0)
  addFallback('link4', j4, new T.BoxGeometry(0.08, 0.034, 0.034), fbDark, 0.04, 0, 0)
  addFallback('link5', j5, new T.CylinderGeometry(0.025, 0.025, 0.054, 18), fbDark, 0, 0, 0, Math.PI / 2, 0, 0)
  addFallback('link6', j6, new T.CylinderGeometry(0.019, 0.019, 0.012, 18), fbGray, 0, 0, -0.006, Math.PI / 2, 0, 0)
  addFallback('flange', j6, new T.CylinderGeometry(0.028, 0.028, 0.01, 20), fbGray, 0, 0, 0.005, Math.PI / 2, 0, 0)
  addFallback('gripper_base', gripperBase, new T.BoxGeometry(0.06, 0.08, 0.06), fbDark, 0, 0, 0.032)
  addFallback('gripper_link1', gripSlide1, new T.BoxGeometry(0.024, 0.065, 0.016), fbDark, 0, -0.038, 0.012)
  addFallback('gripper_link2', gripSlide2, new T.BoxGeometry(0.024, 0.065, 0.016), fbDark, 0, -0.038, 0.012)

  const PART_TARGETS = [
    ['base_link', baseGroup],
    ['link1', j1],
    ['link2', j2],
    ['link3', j3],
    ['link4', j4],
    ['link5', j5],
    ['link6', j6],
    ['flange', j6],
    ['gripper_base', gripperBase],
    ['gripper_link1', gripSlide1],
    ['gripper_link2', gripSlide2],
  ]

  // Secondary translucent real-CAD ghost kinematic tree for IK preview & rehearsal
  const ghostRoot = grp(world, 0, 0, 0)
  ghostRoot.rotation.x = -Math.PI / 2
  ghostRoot.scale.setScalar(10)
  ghostRoot.visible = false
  const gBaseGroup = grp(ghostRoot)
  const gj1 = grp(urdfOrigin(gBaseGroup, [0, 0, 0.123], [0, 0, Math.PI]))
  const gj2 = grp(urdfOrigin(gj1, [0, 0, 0], [-Math.PI / 2, -3.005806, -Math.PI]))
  const gj3 = grp(urdfOrigin(gj2, [0.28503, 0, 0], [0, 0, 2.8380798]))
  const gj4 = grp(urdfOrigin(gj3, [0.27364, 0, 0], [0, 0, 0.0806342]))
  const gj5 = grp(urdfOrigin(gj4, [0.07466, 0, 0], [-Math.PI / 2, Math.PI / 2, 0]))
  const gj6 = grp(urdfOrigin(gj5, [0, -0.035, 0], [Math.PI / 2, 0, 0]))
  const ghostJoints = [gj1, gj2, gj3, gj4, gj5, gj6]
  const ghostGripBase = grp(urdfOrigin(gj6, [0, 0, 0.0045], [0, 0, Math.PI / 2]))
  const ghostSlide1 = grp(urdfOrigin(ghostGripBase, [0, 0, 0.138], [Math.PI / 2, 0, 0]))
  const ghostSlide2 = grp(urdfOrigin(ghostGripBase, [0, 0, 0.138], [Math.PI / 2, 0, -Math.PI]))
  const GHOST_TARGETS = {
    base_link: gBaseGroup,
    link1: gj1,
    link2: gj2,
    link3: gj3,
    link4: gj4,
    link5: gj5,
    link6: gj6,
    flange: gj6,
    gripper_base: ghostGripBase,
    gripper_link1: ghostSlide1,
    gripper_link2: ghostSlide2,
  }
  const ghostFallbacks = {}
  for (const [k, fb] of Object.entries(fallbacks)) {
    const gParent = GHOST_TARGETS[k]
    if (!gParent) continue
    const gm = new T.Mesh(fb.geometry, ghostMat)
    gm.position.copy(fb.position)
    gm.rotation.copy(fb.rotation)
    gParent.add(gm)
    ghostFallbacks[k] = gm
  }

  // Subtle tabletop clearance warning disc (shown when min_z_mm < 60 mm)
  const safetyDisc = new T.Mesh(
    new T.CircleGeometry(0.45, 48),
    new T.MeshBasicMaterial({
      color: 0xe69f00,
      transparent: true,
      opacity: 0.16,
      side: T.DoubleSide,
      depthWrite: false,
    })
  )
  safetyDisc.position.set(0, 0, 0.002)
  safetyDisc.visible = false
  robotRoot.add(safetyDisc)

  // Wrist-mounted Orbbec DaBai DC1 mockup & toggleable FOV frustum on flange j6
  const camRig = grp(j6, 0, -0.065, 0.035)
  camRig.rotation.set(-15 * RAD, 0, 0, 'ZYX')
  const camBody = mesh(
    camRig,
    new T.BoxGeometry(0.068, 0.022, 0.024),
    new T.MeshStandardMaterial({ color: 0xe7ecf2, roughness: 0.38, metalness: 0.15 }),
    0, 0, -0.012
  )
  mesh(
    camRig,
    new T.BoxGeometry(0.058, 0.012, 0.004),
    new T.MeshStandardMaterial({ color: 0x15191f, roughness: 0.25, metalness: 0.6 }),
    0, 0, 0.001
  )
  camBody.name = 'dabai_body'
  const fovMat = new T.LineBasicMaterial({
    color: 0x00a8ff,
    transparent: true,
    opacity: 0.45,
  })
  const fovLine = new T.LineSegments(new T.BufferGeometry(), fovMat)
  fovLine.name = 'dabai_fov'
  camRig.add(fovLine)
  let showFov = true

  function rebuildFovGeometry(fovH = 67, fovV = 42) {
    const zn = 0.15
    const zf = 0.65
    const th = Math.tan(Math.max(10, Math.min(60, fovH * 0.5)) * RAD)
    const tv = Math.tan(Math.max(10, Math.min(60, fovV * 0.5)) * RAD)
    const nh = zn * th, nv = zn * tv
    const fh = zf * th, fv = zf * tv
    const n0 = [-nh, -nv, zn], n1 = [nh, -nv, zn], n2 = [nh, nv, zn], n3 = [-nh, nv, zn]
    const f0 = [-fh, -fv, zf], f1 = [fh, -fv, zf], f2 = [fh, fv, zf], f3 = [-fh, fv, zf]
    const o = [0, 0, 0]
    const segs = [
      // Origin rays
      o, f0, o, f1, o, f2, o, f3,
      // Near rect
      n0, n1, n1, n2, n2, n3, n3, n0,
      // Far rect
      f0, f1, f1, f2, f2, f3, f3, f0,
    ]
    const arr = new Float32Array(segs.length * 3)
    for (let i = 0; i < segs.length; i++) {
      arr[i * 3] = segs[i][0]
      arr[i * 3 + 1] = segs[i][1]
      arr[i * 3 + 2] = segs[i][2]
    }
    fovLine.geometry.dispose()
    const g = new T.BufferGeometry()
    g.setAttribute('position', new T.BufferAttribute(arr, 3))
    fovLine.geometry = g
  }
  rebuildFovGeometry(67, 42)

  function setCameraExtrinsics(cfg) {
    const fc = cfg?.flange_to_cam || {}
    camRig.position.set(
      (Number(fc.x_mm) || 0) / 1000,
      (Number(fc.y_mm ?? -65)) / 1000,
      (Number(fc.z_mm ?? 35)) / 1000
    )
    camRig.rotation.set(
      (Number(fc.rx_deg ?? -15)) * RAD,
      (Number(fc.ry_deg) || 0) * RAD,
      (Number(fc.rz_deg) || 0) * RAD,
      'ZYX'
    )
    rebuildFovGeometry(Number(cfg?.fov_h_deg) || 67, Number(cfg?.fov_v_deg) || 42)
    robotRoot.updateMatrixWorld(true)
    paint()
  }

  function setShowFov(visible) {
    showFov = !!visible
    fovLine.visible = showFov
    paint()
  }

  // 3D base-frame vision target marker with floor drop-line
  const targetGroup = grp(robotRoot)
  targetGroup.visible = false
  const targetSphere = mesh(
    targetGroup,
    new T.SphereGeometry(0.011, 20, 20),
    new T.MeshBasicMaterial({ color: 0xff6b35 })
  )
  targetSphere.name = 'vision_target'
  mesh(
    targetGroup,
    new T.RingGeometry(0.016, 0.020, 32),
    new T.MeshBasicMaterial({ color: 0xff8c42, side: T.DoubleSide, transparent: true, opacity: 0.85 })
  )
  const dropLineGeo = new T.BufferGeometry()
  dropLineGeo.setAttribute('position', new T.BufferAttribute(new Float32Array(6), 3))
  const dropLine = new T.Line(
    dropLineGeo,
    new T.LineBasicMaterial({ color: 0xff6b35, transparent: true, opacity: 0.55 })
  )
  targetGroup.add(dropLine)
  let lastTargetKey = ''
  function setTargetMarker(baseXyzMm) {
    const key = JSON.stringify(baseXyzMm)
    if (lastTargetKey === key) return
    lastTargetKey = key
    if (!baseXyzMm || baseXyzMm.length !== 3 || baseXyzMm.some(v => !Number.isFinite(v))) {
      targetGroup.visible = false
      paint()
      return
    }
    const xm = baseXyzMm[0] / 1000
    const ym = baseXyzMm[1] / 1000
    const zm = baseXyzMm[2] / 1000
    targetGroup.position.set(xm, ym, zm)
    const pos = dropLineGeo.attributes.position.array
    pos[0] = 0; pos[1] = 0; pos[2] = 0
    pos[3] = 0; pos[4] = 0; pos[5] = -zm
    dropLineGeo.attributes.position.needsUpdate = true
    targetGroup.visible = true
    paint()
  }

  // Live colored 3D point cloud attached directly to wrist camRig (camera optical frame, meters).
  // Moves instantaneously with the arm on the GPU at zero CPU cost and stays aligned with dabai_fov.
  const pcMat = new T.PointsMaterial({ size: 2.8, vertexColors: true, sizeAttenuation: false })
  const pcObj = new T.Points(new T.BufferGeometry(), pcMat)
  pcObj.name = 'rgbd_pointcloud'
  pcObj.visible = false
  camRig.add(pcObj)

  function setPointCloud(positionsFloat32, colorsFloat32) {
    pcObj.geometry.dispose()
    if (!positionsFloat32 || !positionsFloat32.length || !colorsFloat32 || !colorsFloat32.length) {
      pcObj.geometry = new T.BufferGeometry()
      pcObj.visible = false
      paint()
      return
    }
    const g = new T.BufferGeometry()
    g.setAttribute('position', new T.BufferAttribute(positionsFloat32, 3))
    g.setAttribute('color', new T.BufferAttribute(colorsFloat32, 3))
    g.computeBoundingSphere()
    pcObj.geometry = g
    pcObj.visible = true
    paint()
  }

  const DEFAULT_TARGET = [-0.15, 1.85, 0.0]
  let theta = 0.40
  let phi = 0.25
  let zoom = 1.0
  let [tx, ty, tz] = DEFAULT_TARGET
  let lastFrustumHalfH = 3.0
  let drag = null

  function paint() {
    const w = host.clientWidth, h = host.clientHeight
    if (!w || !h) return
    if (renderer.domElement.clientWidth !== w || renderer.domElement.clientHeight !== h) {
      renderer.setSize(w, h, false)
    }
    const v = Math.max(3.0, 3.0 * h / w) / zoom
    lastFrustumHalfH = v
    camera.top = v
    camera.bottom = -v
    camera.left = -v * w / h
    camera.right = -camera.left
    const dist = 14
    camera.position.set(
      tx + dist * Math.sin(theta) * Math.cos(phi),
      ty + dist * Math.sin(phi),
      tz + dist * Math.cos(theta) * Math.cos(phi)
    )
    camera.lookAt(tx, ty, tz)
    camera.updateProjectionMatrix()
    renderer.render(world, camera)
    const zEl = document.getElementById('zoom')
    if (zEl) zEl.textContent = Math.round(zoom * 100) + '%'
  }

  function restore() {
    theta = 0.40
    phi = 0.25
    zoom = 1.0
    ;[tx, ty, tz] = DEFAULT_TARGET
    paint()
  }

  function endDrag() {
    drag = null
    host.classList.remove('orbiting', 'panning')
  }

  host.addEventListener('contextmenu', e => e.preventDefault())
  host.onpointerdown = e => {
    if (![0, 1, 2].includes(e.button)) return
    const isPan = e.button === 2 || e.button === 1 || (e.button === 0 && e.shiftKey)
    if (isPan) e.preventDefault()
    drag = {
      pointerId: e.pointerId,
      mode: isPan ? 'pan' : 'rotate',
      clientX: e.clientX,
      clientY: e.clientY,
    }
    host.classList.toggle('panning', isPan)
    host.classList.toggle('orbiting', !isPan)
    host.setPointerCapture(e.pointerId)
  }
  host.onpointerup = e => {
    if (drag && e.pointerId === drag.pointerId) endDrag()
  }
  host.onpointercancel = endDrag
  host.onlostpointercapture = endDrag
  host.onpointermove = e => {
    if (!drag || e.pointerId !== drag.pointerId) return
    const dx = e.clientX - drag.clientX
    const dy = e.clientY - drag.clientY
    drag.clientX = e.clientX
    drag.clientY = e.clientY
    if (drag.mode === 'pan') {
      const [dtx, dty, dtz] = computeOrbitPanDelta(
        dx,
        dy,
        host.clientHeight || 1,
        lastFrustumHalfH,
        theta,
        phi
      )
      tx = T.MathUtils.clamp(tx + dtx, -12, 12)
      ty = T.MathUtils.clamp(ty + dty, -3, 10)
      tz = T.MathUtils.clamp(tz + dtz, -12, 12)
    } else {
      theta -= dx * 0.009
      phi = T.MathUtils.clamp(phi + dy * 0.009, 0.03, 1.46)
    }
    paint()
  }
  host.onwheel = e => {
    e.preventDefault()
    zoom = T.MathUtils.clamp(zoom * Math.exp(-e.deltaY * 0.0012), 0.45, 3.5)
    paint()
  }
  new ResizeObserver(() => {
    renderer.setSize(host.clientWidth || 1, host.clientHeight || 1, false)
    paint()
  }).observe(host)

  let last = ''
  function update(q, width) {
    const key = JSON.stringify([q, width])
    if (last === key) return
    last = key
    robotRoot.visible = !!q
    if (q) {
      for (let i = 0; i < 6; i++) {
        joints[i].rotation.z = (Number(q[i]) || 0) * RAD
      }
      gripperBase.visible = width != null
      const wM = width == null ? 0 : Math.max(0, Math.min(100, Number(width) || 0)) / 1000
      gripSlide1.position.z = wM * 0.5
      gripSlide2.position.z = wM * 0.5
      robotRoot.updateMatrixWorld(true)
    }
    paint()
  }

  let lastGhost = ''
  function setGhost(q, width) {
    const key = JSON.stringify([q, width])
    if (lastGhost === key) return
    lastGhost = key
    ghostRoot.visible = !!(q && q.length >= 6)
    if (ghostRoot.visible) {
      for (let i = 0; i < 6; i++) {
        ghostJoints[i].rotation.z = (Number(q[i]) || 0) * RAD
      }
      ghostGripBase.visible = width != null
      const wM = width == null ? 0 : Math.max(0, Math.min(100, Number(width) || 0)) / 1000
      ghostSlide1.position.z = wM * 0.5
      ghostSlide2.position.z = wM * 0.5
      ghostRoot.updateMatrixWorld(true)
    }
    paint()
  }

  function setClearanceWarn(level) {
    if (level === 'err') {
      safetyDisc.material.color.setHex(0xd13438)
      safetyDisc.material.opacity = 0.24
      safetyDisc.visible = true
    } else if (level === 'warn') {
      safetyDisc.material.color.setHex(0xe69f00)
      safetyDisc.material.opacity = 0.16
      safetyDisc.visible = true
    } else {
      safetyDisc.visible = false
    }
    paint()
  }

  function setTheme(darkMode) {
    if (darkMode) {
      world.fog = new T.Fog(0x272727, 13, 24)
      floor.material.color.setHex(0x4b5866)
      floor.material.opacity = 0.45
      accent.color.setHex(0x60cdff)
      ring.material.color.setHex(0x60cdff)
      hemiLight.intensity = 2.05
      keyLight.intensity = 2.25
      fillLight.intensity = 1.55
      rimLight.intensity = 1.65
    } else {
      world.fog = new T.Fog(0xf7f9fc, 13, 24)
      floor.material.color.setHex(0xc5d3dc)
      floor.material.opacity = 0.55
      accent.color.setHex(0x0067c0)
      ring.material.color.setHex(0x0067c0)
      hemiLight.intensity = 1.65
      keyLight.intensity = 2.05
      fillLight.intensity = 1.25
      rimLight.intensity = 1.15
    }
    paint()
  }

  // Load all 11 official PiPER X + 100mm AGX gripper CAD meshes in parallel
  const hintEl = document.getElementById('sceneHintText')
  if (hintEl) hintEl.textContent = '正在加载 PiPER X 实机模型…'
  let loadedCount = 0
  let failedCount = 0
  Promise.all(
    PART_TARGETS.map(async ([name, parent]) => {
      try {
        const res = await fetch(`meshes/piper_x/${name}.bin`)
        if (!res.ok) throw new Error(`HTTP ${res.status}`)
        const geo = parsePmh1(await res.arrayBuffer())
        const obj = new T.Mesh(geo, cadMat)
        obj.name = name
        parent.add(obj)
        const gParent = GHOST_TARGETS[name]
        if (gParent) {
          const gObj = new T.Mesh(geo, ghostMat)
          gObj.name = 'ghost_' + name
          gParent.add(gObj)
          const gfb = ghostFallbacks[name]
          if (gfb) {
            gParent.remove(gfb)
            delete ghostFallbacks[name]
          }
        }
        const fb = fallbacks[name]
        if (fb) {
          parent.remove(fb)
          fb.geometry.dispose()
          delete fallbacks[name]
        }
        loadedCount++
        paint()
      } catch (err) {
        failedCount++
        console.warn(`Failed to load CAD mesh ${name}:`, err)
      }
    })
  ).then(() => {
    if (!hintEl) return
    if (failedCount === 0 && loadedCount === PART_TARGETS.length) {
      hintEl.textContent = 'PiPER X 官方实机 3D 模型 · 左键旋转 · 右键平移 · 滚轮缩放'
    } else if (loadedCount > 0) {
      hintEl.textContent = `实机模型部分加载 (${loadedCount}/${PART_TARGETS.length}) · 左键旋转 · 右键平移 · 滚轮缩放`
    } else {
      hintEl.textContent = '实机模型未加载（使用示意模型） · 左键旋转 · 右键平移 · 滚轮缩放'
    }
  })

  update([0, 0, 0, 0, 0, 0], 0)
  restore()
  return {
    update,
    restore,
    setTheme,
    setGhost,
    setClearanceWarn,
    setCameraExtrinsics,
    setShowFov,
    setTargetMarker,
    setPointCloud,
  }
}
