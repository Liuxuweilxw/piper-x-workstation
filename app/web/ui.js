/** PiPER X Windows 11 Workstation main UI orchestrator. */
import { initVision } from './vision.js'
import { injectIcons } from './js/icons.js'
import { bootstrapSession, createApiClient, downloadJson } from './js/api.js'
import { createVisionLinkModule } from './js/vision_link.js'
import { createDatasetModule } from './js/dataset.js'

const $ = id => document.getElementById(id)
injectIcons(document)

const session = bootstrapSession()
const { utilApi, armApi, downloadSessionZip, sendKeepalive } = createApiClient(session)

// Theme persistence
const THEME_KEY = 'piperXThemeV2'
let isDark = localStorage.getItem(THEME_KEY) === 'dark'
let scene = null
function applyTheme(dark) {
  isDark = !!dark
  document.documentElement.dataset.theme = isDark ? 'dark' : 'light'
  localStorage.setItem(THEME_KEY, isDark ? 'dark' : 'light')
  scene?.setTheme?.(isDark)
}
applyTheme(isDark)
$('themeBtn').onclick = () => applyTheme(!isDark)

// Workstation state
let s = null
let step = 1
let moveSpeed = 10
let demoSpeed = 15
let ctrlMode = 'joint'
let cartRef = 'tcp'
let cartPosStep = 10
let cartRotStep = 5
let busy = false
let polling = false
let online = false
let toastTimer
let pollTimer
let lastError = ''
let lastNoticeId = 0
let lastBmKey = ''
let lastAxesKey = ''
let lastDemosKey = ''
let wasHoming = false
let wasDisconnecting = false
let serial = 0
let activeEditingJoint = -1
let activeEditingGrip = false
let activeEditingCart = -1
let ghostActive = false
let rehearsalToken = 0
let rehearsalRaf = 0

const QUICK_POSES = {
  home: { name: '归零位', q: [0, 0, 0, 0, 0, 0], width: 0 },
  observe: { name: '高位观测', q: [0, 50, -68, 10, 0, 0], width: 20 },
  standby: { name: '舒适待命', q: [0, 36, -62, 0, 26, 0], width: 48 },
}

const BM_KEY = 'piperXBookmarksV1'
let bookmarks = []
try {
  bookmarks = JSON.parse(localStorage.getItem(BM_KEY) || '[]')
  if (!Array.isArray(bookmarks)) bookmarks = []
} catch {
  bookmarks = []
}
function persistBookmarks() {
  try {
    localStorage.setItem(BM_KEY, JSON.stringify(bookmarks))
  } catch {}
}

// Operation logs
const entries = []
function renderLogEntries() {
  const q = $('logFilter').value.trim().toLowerCase()
  const host = $('history')
  host.innerHTML = ''
  for (const item of entries) {
    if (q && !item.msg.toLowerCase().includes(q) && !item.mode.includes(q)) continue
    const line = document.createElement('div')
    line.className = 'entry'
    const t = document.createElement('time')
    t.textContent = item.when
    const m = document.createElement('span')
    m.className = 'modeTag'
    m.textContent = item.mode
    const msg = document.createElement('span')
    msg.textContent = item.msg
    line.append(t, m, msg)
    host.append(line)
  }
}
function log(msg) {
  const when = new Date().toLocaleTimeString('zh-CN', { hour12: false })
  const mode = s?.real ? '真机' : '模拟'
  entries.unshift({ when, mode, msg })
  if (entries.length > 400) entries.pop()
  renderLogEntries()
}
$('logFilter').oninput = renderLogEntries
$('export').onclick = () => downloadJson('PiPER-Log', entries)

function notify(text) {
  clearTimeout(toastTimer)
  $('toast').textContent = text
  $('toast').hidden = false
  toastTimer = setTimeout(() => {
    $('toast').hidden = true
  }, 4200)
}

function ask(title, text, ok, fn, altText, altFn, checkboxText, checkboxDefault = true) {
  const d = $('dialog')
  $('topic').textContent = title
  $('message').textContent = text
  $('confirm').textContent = ok
  $('cancel').hidden = !fn
  $('alt').hidden = !altText
  $('dlgCheckWrap').hidden = !checkboxText
  if (checkboxText) {
    $('dlgCheckText').textContent = checkboxText
    $('dlgCheck').checked = checkboxDefault
  }
  if (altText) {
    $('alt').textContent = altText
    $('alt').onclick = () => {
      d.close()
      altFn?.()
    }
  }
  $('confirm').onclick = () => {
    const chk = $('dlgCheck').checked
    d.close()
    fn?.(chk)
  }
  $('cancel').onclick = () => d.close()
  $('dialogStop').hidden = !s?.real
  $('dialogStop').onclick = () => {
    d.close()
    $('stop').click()
  }
  d.showModal()
}

$('help').onclick = () =>
  ask(
    'PiPER X Windows 11 工作站使用指南',
    '1. 启动与归零：连接真机时默认勾选「连接后立即自动安全归零」，系统会先闭合夹爪，再沿防刮擦路径抬高并回正至 0°；顶栏实时显示 CAN 帧率、使能轴数与当前运动阶段。\n\n' +
      '2. 三维视口操作：支持鼠标左键拖动旋转、右键拖动 1:1 跟手平移（兼容中键与 Shift+左键）、滚轮平滑缩放（45%～350%），点击右上角旋转图标可一键还原视角与平移中心。\n\n' +
      '3. 精准控制：支持关节滑块/键入角度与末端笛卡尔（TCP / 法兰）3D 虚影预览控制。每次动作到位前自动锁定下一次调节，确保安全。\n\n' +
      '4. 视觉联动与采集：在「视觉与深度」页勾选 RGB / 深度 / 红外并开启相机，点击静止物体即可锁定其基座世界坐标并规划安全抓取；在「数据采集」页可同步录制 RGB-D/IR 与运动学数据包。\n\n' +
      '5. 断开与急停：断开时可选「回零复位并断开」或「直接断开」。键盘 Space 可触发急停（非输入框焦点时），Esc 可停止预演/取消播放/清除虚影。',
    '知道了',
  )

// NavigationView switching
let datasetMod = null
function tab(name) {
  document.querySelectorAll('.navItem').forEach(b => b.classList.toggle('active', b.dataset.tab === name))
  document.querySelectorAll('.tabPage').forEach(sec => {
    sec.hidden = sec.id !== 'tab-' + name
  })
  if (name === 'devices') runDiagnostics()
  if (name === 'dataset') datasetMod?.refreshDatasetPanel?.()
}
document.querySelectorAll('.navItem').forEach(b => {
  b.onclick = () => tab(b.dataset.tab)
})
$('expand').onclick = () => tab('vision')

// Ghost preview helpers
function showGhost(q, width) {
  ghostActive = true
  scene?.setGhost?.(q, width)
  $('cartClearGhost').hidden = false
}
function clearGhost() {
  ghostActive = false
  scene?.setGhost?.(null, null)
  $('cartClearGhost').hidden = true
}

// Vision link & Eye-in-Hand module
const visionLink = createVisionLinkModule({
  $,
  utilApi,
  notify,
  log,
  tab,
  getState: () => s,
  getScene: () => scene,
  getMoveSpeed: () => moveSpeed,
  showGhost,
  startRehearsal: steps => startRehearsal(steps),
  runPlay: (steps, title, loops) => runPlay(steps, title, loops),
  appendBookmark: bm => appendBookmark(bm),
})

// Camera & Vision renderer
const vision = initVision({
  log,
  save: downloadJson,
  notify,
  tab,
  session,
  depthApi: utilApi,
  onCamState: st => {
    $('pillCam').textContent = st.label
    $('pillCam').className = 'pill ' + (st.active ? 'ready on' : 'neutral')
  },
  onTargetSample: sample => visionLink.onTargetSample(sample),
  onTargetLock: sample => visionLink.onTargetLock(sample),
})

// Dataset & 3D Point Cloud module
datasetMod = createDatasetModule({
  $,
  utilApi,
  downloadSessionZip,
  ask,
  notify,
  log,
  tab,
  vision,
  getScene: () => scene,
  getCamToBaseFn: () => visionLink.getCamToBaseFn(),
})

// Dynamic Joint Control builder
function canMove() {
  const locked = !s?.unlocked
  const homed = s?.homed !== false
  const error = !online || s?.stopped || s?.fault
  return !(busy || locked || !!error || !homed || s?.homing || s?.disconnecting || s?.playing || s?.moving || s?.waiting)
}

function buildAxes() {
  const dof = s?.dof || 6
  const names = s?.joint_names || ['底座', '肩部', '肘部', '腕部俯仰', '腕部偏航', '末端旋转']
  const limits = s?.limits || [[-150, 150], [0, 180], [-170, 0], [-89, 89], [-89, 89], [-165, 165]]
  const key = JSON.stringify([dof, names, limits])
  if (key === lastAxesKey) return
  lastAxesKey = key
  const host = $('axes')
  host.innerHTML = ''
  for (let i = 0; i < dof; i++) {
    const [lo, hi] = limits[i]
    const row = document.createElement('div')
    row.className = 'axis'
    row.dataset.j = String(i)
    row.innerHTML =
      `<div class="axisTop">` +
      `<div class="axisName"><strong>J${i + 1}</strong><span>${names[i] || ''}</span><small class="axisRange">${lo}° ~ ${hi}°</small></div>` +
      `<b class="axisVal">—</b>` +
      `</div>` +
      `<div class="axisControls">` +
      `<input class="winSlider" type="range" min="${lo}" max="${hi}" step="0.5" value="0" aria-label="J${i + 1} 角度滑块">` +
      `<input class="numInput" type="number" min="${lo}" max="${hi}" step="0.5" value="0" aria-label="J${i + 1} 目标角度">` +
      `<button class="goBtn accent">前往</button>` +
      `<button class="stepBtn" aria-label="J${i + 1} 减少">−</button>` +
      `<button class="stepBtn" aria-label="J${i + 1} 增加">＋</button>` +
      `</div>`
    const slider = row.querySelector('.winSlider')
    const num = row.querySelector('.numInput')
    const go = row.querySelector('.goBtn')
    const [btnMinus, btnPlus] = row.querySelectorAll('.stepBtn')

    const sendTarget = () => {
      const val = parseFloat(num.value)
      if (!Number.isFinite(val)) {
        notify('请输入有效角度数值')
        return
      }
      const clamped = Math.max(lo, Math.min(hi, val))
      num.value = clamped.toFixed(1)
      slider.value = String(clamped)
      activeEditingJoint = -1
      send('move_joint', { joint: i, target: +clamped.toFixed(2), speed: moveSpeed }, `J${i + 1} → ${clamped.toFixed(1)}° (速度 ${moveSpeed}%)`)
    }
    slider.onpointerdown = () => { activeEditingJoint = i }
    slider.oninput = () => { activeEditingJoint = i; num.value = (+slider.value).toFixed(1) }
    slider.onchange = () => {
      if (busy || !canMove()) { activeEditingJoint = -1; return }
      sendTarget()
    }
    num.onfocus = () => { activeEditingJoint = i }
    num.onblur = () => { if (activeEditingJoint === i) activeEditingJoint = -1 }
    num.oninput = () => {
      const v = parseFloat(num.value)
      if (Number.isFinite(v)) slider.value = String(Math.max(lo, Math.min(hi, v)))
    }
    num.onkeydown = e => { if (e.key === 'Enter') { e.preventDefault(); sendTarget() } }
    go.onclick = sendTarget
    btnMinus.onclick = () => send('jog', { joint: i, delta: -step }, `J${i + 1} 点动 -${step}°`)
    btnPlus.onclick = () => send('jog', { joint: i, delta: step }, `J${i + 1} 点动 +${step}°`)
    host.append(row)
  }
}

// Gripper Slider & Numeric Input
const gSlider = $('gripSlider')
const gInput = $('gripInput')
let gripSpeed = 15
const sendGripTarget = () => {
  const val = parseFloat(gInput.value)
  if (!Number.isFinite(val)) { notify('请输入有效夹爪宽度 (0–100 mm)'); return }
  const w = Math.max(0, Math.min(100, val))
  gInput.value = w.toFixed(1)
  gSlider.value = String(w)
  activeEditingGrip = false
  send('set_gripper', { width: +w.toFixed(1), speed: gripSpeed }, `夹爪 → ${w.toFixed(1)} mm (${gripSpeed} mm/s)`)
}
gSlider.onpointerdown = () => { activeEditingGrip = true }
gSlider.oninput = () => { activeEditingGrip = true; gInput.value = (+gSlider.value).toFixed(1) }
gSlider.onchange = () => { if (!busy && canMove() && s?.width != null) sendGripTarget(); else activeEditingGrip = false }
gInput.onfocus = () => { activeEditingGrip = true }
gInput.onblur = () => { activeEditingGrip = false }
gInput.oninput = () => {
  const v = parseFloat(gInput.value)
  if (Number.isFinite(v)) gSlider.value = String(Math.max(0, Math.min(100, v)))
}
gInput.onkeydown = e => { if (e.key === 'Enter') { e.preventDefault(); sendGripTarget() } }
$('gripGo').onclick = sendGripTarget

$('gripSpeeds')?.querySelectorAll('button').forEach(b => {
  b.onclick = () => {
    $('gripSpeeds').querySelector('.chosen')?.classList.remove('chosen')
    b.classList.add('chosen')
    gripSpeed = parseFloat(b.dataset.gspd) || 15
  }
})
document.querySelectorAll('[data-grip]').forEach(b => {
  b.onclick = () => send('grip', { delta: +b.dataset.grip, speed: gripSpeed }, `夹爪点动 ${b.dataset.grip} mm`)
})
document.querySelectorAll('[data-grip-set]').forEach(b => {
  b.onclick = () => send('set_gripper', { width: +b.dataset.gripSet, speed: gripSpeed }, `夹爪 → ${b.dataset.gripSet} mm (${gripSpeed} mm/s)`)
})

// Segmented controls
$('steps').querySelectorAll('button').forEach(b => {
  b.onclick = () => { $('steps').querySelector('.chosen').classList.remove('chosen'); b.classList.add('chosen'); step = parseFloat(b.textContent) }
})
$('moveSpeed').querySelectorAll('button').forEach(b => {
  b.onclick = () => { $('moveSpeed').querySelector('.chosen').classList.remove('chosen'); b.classList.add('chosen'); moveSpeed = +b.dataset.spd }
})
$('demoSpeed').querySelectorAll('button').forEach(b => {
  b.onclick = () => { $('demoSpeed').querySelector('.chosen').classList.remove('chosen'); b.classList.add('chosen'); demoSpeed = +b.dataset.spd }
})

// Cartesian XYZ/RPY Controls
const CART_AXES = [
  { key: 'x', label: 'X', unit: 'mm', min: -550, max: 550, step: 1 },
  { key: 'y', label: 'Y', unit: 'mm', min: -550, max: 550, step: 1 },
  { key: 'z', label: 'Z', unit: 'mm', min: -50, max: 650, step: 1 },
  { key: 'rx', label: 'Rx', unit: '°', min: -180, max: 180, step: 1 },
  { key: 'ry', label: 'Ry', unit: '°', min: -180, max: 180, step: 1 },
  { key: 'rz', label: 'Rz', unit: '°', min: -180, max: 180, step: 1 },
]
const cartInputs = []
function buildCartAxes() {
  const host = $('cartAxes')
  if (host.children.length) return
  CART_AXES.forEach((ax, i) => {
    const row = document.createElement('div')
    row.className = 'cartRow'
    row.innerHTML =
      `<div class="cartLabel"><strong>${ax.label}</strong><small>${ax.unit}</small></div>` +
      `<span class="cartLive">—</span>` +
      `<input class="numInput" type="number" min="${ax.min}" max="${ax.max}" step="${ax.step}" value="0" aria-label="${ax.label} 目标${ax.unit}">` +
      `<button class="stepBtn" aria-label="${ax.label} 减少">−</button>` +
      `<button class="stepBtn" aria-label="${ax.label} 增加">＋</button>`
    const num = row.querySelector('.numInput')
    const [bMinus, bPlus] = row.querySelectorAll('.stepBtn')
    num.onfocus = () => { activeEditingCart = i }
    num.onblur = () => { if (activeEditingCart === i) activeEditingCart = -1 }
    num.onkeydown = e => { if (e.key === 'Enter') { e.preventDefault(); runCartTarget() } }
    const jog = sign => {
      const d = [0, 0, 0, 0, 0, 0]
      d[i] = sign * (i < 3 ? cartPosStep : cartRotStep)
      clearGhost()
      send(
        'move_cartesian',
        { delta: d, ref: cartRef, speed: moveSpeed, label: `${ax.label} ${sign > 0 ? '+' : ''}${d[i]}${ax.unit}` },
        `末端 ${ax.label} ${sign > 0 ? '+' : ''}${d[i]}${ax.unit}`,
      )
    }
    bMinus.onclick = () => jog(-1)
    bPlus.onclick = () => jog(1)
    cartInputs.push(num)
    host.append(row)
  })
}
buildCartAxes()

function currentRefPose() {
  return cartRef === 'tcp' ? (s?.tcp_pose_eff || s?.flange_pose_eff) : s?.flange_pose_eff
}
function readCartTarget() {
  const vals = cartInputs.map(el => parseFloat(el.value))
  return vals.some(v => !Number.isFinite(v)) ? null : vals
}
function setCartInfo(text, kind = '') {
  const el = $('cartPreviewInfo')
  el.textContent = text
  el.className = 'cartPreviewInfo ' + (kind || 'muted')
}
async function previewCartTarget(target, label = '目标位姿') {
  try {
    const res = await utilApi('preview_pose', { target, ref: cartRef, q: s?.q })
    if (res.ok && res.q) {
      showGhost(res.q, s?.width)
      setCartInfo(`✅ 虚影已更新（${label}）· 路径最低离地 ${res.min_z_mm.toFixed(0)} mm · 最大关节变化 ${res.max_jump_deg.toFixed(1)}°`, 'ok')
    } else {
      if (res.q) showGhost(res.q, s?.width)
      else clearGhost()
      setCartInfo(`⚠️ ${res.error || '无法解算该目标位姿'}`, 'err')
    }
  } catch (e) {
    setCartInfo('预览请求失败：' + e.message, 'err')
  }
}
function runCartTarget() {
  const target = readCartTarget()
  if (!target) { notify('请填写有效的 6 项目标位姿数值'); return }
  clearGhost()
  send('move_cartesian', { target, ref: cartRef, speed: moveSpeed, label: '末端直达' }, `末端前往 [${target.slice(0, 3).map(v => v.toFixed(0)).join(', ')}] mm`)
}

$('ctrlMode').querySelectorAll('button').forEach(b => {
  b.onclick = () => {
    ctrlMode = b.dataset.mode
    $('ctrlMode').querySelectorAll('button').forEach(x => {
      const on = x === b
      x.classList.toggle('chosen', on)
      x.setAttribute('aria-selected', on ? 'true' : 'false')
    })
    $('paneJointCtrl').hidden = ctrlMode !== 'joint'
    $('paneCartCtrl').hidden = ctrlMode !== 'cart'
    if (ctrlMode === 'cart') render()
  }
})
$('cartRef').querySelectorAll('button').forEach(b => {
  b.onclick = () => {
    $('cartRef').querySelector('.chosen').classList.remove('chosen')
    b.classList.add('chosen')
    cartRef = b.dataset.ref
    activeEditingCart = -1
    render()
  }
})
$('cartPosStep').querySelectorAll('button').forEach(b => {
  b.onclick = () => { $('cartPosStep').querySelector('.chosen').classList.remove('chosen'); b.classList.add('chosen'); cartPosStep = +b.dataset.pstep }
})
$('cartRotStep').querySelectorAll('button').forEach(b => {
  b.onclick = () => { $('cartRotStep').querySelector('.chosen').classList.remove('chosen'); b.classList.add('chosen'); cartRotStep = +b.dataset.rstep }
})
$('cartPreview').onclick = () => {
  const target = readCartTarget()
  if (!target) { notify('请填写有效的目标位姿'); return }
  previewCartTarget(target, cartRef === 'tcp' ? 'TCP' : '法兰')
}
$('cartClearGhost').onclick = clearGhost
$('cartGo').onclick = runCartTarget

document.querySelectorAll('[data-att]').forEach(b => {
  b.onclick = () => {
    const p = currentRefPose()
    if (!p) { notify('尚未读取到有效位姿'); return }
    let rz = Math.atan2(p[1], p[0]) * 180 / Math.PI - 90
    if (rz < -180) rz += 360
    if (rz > 180) rz -= 360
    const target = b.dataset.att === 'vertical'
      ? [p[0], p[1], p[2], 180, 0, +rz.toFixed(1)]
      : [p[0], p[1], p[2], -90, 0, +rz.toFixed(1)]
    target.forEach((v, i) => { cartInputs[i].value = v.toFixed(1) })
    previewCartTarget(target, b.dataset.att === 'vertical' ? '垂直下视' : '水平前伸')
  }
})

// Quick Safe Poses & Demos
document.querySelectorAll('[data-qpose]').forEach(b => {
  b.onclick = () => {
    const p = QUICK_POSES[b.dataset.qpose]
    if (!p) return
    if (b.dataset.qpose === 'home' && s?.real) { askHome(); return }
    runPlay([p], `快捷姿态「${p.name}」`)
  }
})

function renderDemoCards(blocked) {
  const demos = s?.demos || []
  const key = JSON.stringify([demos.map(d => d.id), blocked])
  if (key === lastDemosKey) return
  lastDemosKey = key
  const host = $('demoCards')
  host.innerHTML = ''
  for (const d of demos) {
    const card = document.createElement('div')
    card.className = 'demoCard'
    card.innerHTML = `<div class="demoCardHead"><strong>${d.name}</strong><span class="miniBadge">${d.tag || '示例'}</span></div><p>${d.desc}</p>`
    const btn = document.createElement('button')
    btn.className = 'accent'
    btn.textContent = '播放示例'
    btn.disabled = blocked
    btn.onclick = () => runDemo(d.id, d.name, d.desc)
    card.append(btn)
    host.append(card)
  }
}

// 3D Ghost Sequence Rehearsal (never sends hardware commands)
function stopRehearsal() {
  rehearsalToken++
  if (rehearsalRaf) { cancelAnimationFrame(rehearsalRaf); rehearsalRaf = 0 }
  $('rehearsalBar').hidden = true
  clearGhost()
}
$('stopRehearsal').onclick = stopRehearsal

function startRehearsal(customSteps) {
  const srcList = Array.isArray(customSteps) && customSteps.length ? customSteps : bookmarks
  if (!srcList.length || !s?.q) return
  stopRehearsal()
  const tok = ++rehearsalToken
  const seq = srcList.map(bm => ({
    name: bm.name,
    q: bm.q.slice(0, 6),
    width: bm.width != null ? bm.width : s.width,
    speed: bm.speed != null ? bm.speed : demoSpeed,
    dwell: bm.dwell != null ? bm.dwell : 0,
  }))
  tab('home')
  $('rehearsalBar').hidden = false
  let idx = 0, phase = 'move', fromQ = s.q.slice(0, 6), fromW = s.width ?? 48, phaseStart = performance.now(), moveDur = 800
  const setupMove = () => {
    const st = seq[idx]
    const maxDiff = Math.max(...st.q.map((v, j) => Math.abs(v - fromQ[j])))
    moveDur = Math.max(450, Math.min(3500, (maxDiff / Math.max(8, st.speed * 1.8)) * 1000))
    phase = 'move'
    phaseStart = performance.now()
    $('rehearsalText').textContent = `正在 3D 虚影预演 ${idx + 1}/${seq.length} · ${st.name}（不会驱动真机）`
  }
  setupMove()
  const tick = now => {
    if (tok !== rehearsalToken) return
    const st = seq[idx]
    if (phase === 'move') {
      const t = Math.min(1, (now - phaseStart) / moveDur)
      const q = fromQ.map((v, j) => v + (st.q[j] - v) * t)
      const w = st.width != null ? fromW + (st.width - fromW) * t : fromW
      showGhost(q, w)
      if (t >= 1) {
        fromQ = st.q.slice()
        fromW = st.width != null ? st.width : fromW
        if (st.dwell > 0) {
          phase = 'dwell'
          phaseStart = now
          $('rehearsalText').textContent = `3D 预演 ${idx + 1}/${seq.length} · ${st.name}（停顿 ${st.dwell.toFixed(1)}s）`
        } else {
          idx++
          if (idx >= seq.length) { notify('3D 虚影预演已完成'); stopRehearsal(); return }
          setupMove()
        }
      }
    } else if (now - phaseStart >= st.dwell * 1000) {
      idx++
      if (idx >= seq.length) { notify('3D 虚影预演已完成'); stopRehearsal(); return }
      setupMove()
    }
    rehearsalRaf = requestAnimationFrame(tick)
  }
  rehearsalRaf = requestAnimationFrame(tick)
}

// Bookmarks
function renderBookmarks(blocked) {
  const key = JSON.stringify([bookmarks, blocked])
  if (key === lastBmKey) return
  lastBmKey = key
  const host = $('bmList')
  host.innerHTML = ''
  if (!bookmarks.length) {
    const empty = document.createElement('div')
    empty.className = 'bmEmpty'
    empty.textContent = '还没有姿态书签。调节好姿势后点击「记录当前姿态」，即可编排多点动作序列（支持每步宽度、速度与停顿）。'
    host.append(empty)
  } else {
    bookmarks.forEach((bm, idx) => {
      const row = document.createElement('div')
      row.className = 'bmItem'
      const meta = document.createElement('div')
      meta.className = 'bmMeta'
      const title = document.createElement('strong')
      title.textContent = `${idx + 1}. ${bm.name}`
      const coords = document.createElement('code')
      coords.textContent = `[${bm.q.map(v => v.toFixed(1) + '°').join(', ')}]`
      const params = document.createElement('div')
      params.className = 'bmParams'
      const mkMini = (lbl, val, min, max, stepV, ph, onCh) => {
        const l = document.createElement('label')
        l.append(lbl)
        const inp = document.createElement('input')
        inp.type = 'number'
        inp.className = 'bmMiniInput'
        inp.min = String(min); inp.max = String(max); inp.step = String(stepV); inp.placeholder = ph
        if (val != null) inp.value = String(val)
        inp.onchange = () => {
          const v = inp.value.trim() === '' ? null : parseFloat(inp.value)
          if (v !== null && !Number.isFinite(v)) return
          onCh(v === null ? null : Math.max(min, Math.min(max, v)))
          persistBookmarks()
        }
        l.append(inp)
        return l
      }
      params.append(
        mkMini('夹爪', bm.width, 0, 100, 1, '保持', v => { bm.width = v }),
        mkMini('速度%', bm.speed, 5, 25, 1, '全局', v => { bm.speed = v == null ? null : Math.round(v) }),
        mkMini('停顿s', bm.dwell ?? 0, 0, 10, 0.1, '0', v => { bm.dwell = v == null ? 0 : +v.toFixed(1) }),
      )
      meta.append(title, coords, params)
      const acts = document.createElement('div')
      acts.className = 'bmActs'
      const go = document.createElement('button')
      go.textContent = '前往'; go.disabled = blocked
      go.onclick = () => runPlay([bm], `前往「${bm.name}」`, 1)
      const up = document.createElement('button')
      up.textContent = '↑'; up.title = '上移'; up.disabled = idx === 0
      up.onclick = () => { [bookmarks[idx - 1], bookmarks[idx]] = [bookmarks[idx], bookmarks[idx - 1]]; persistBookmarks(); render() }
      const dn = document.createElement('button')
      dn.textContent = '↓'; dn.title = '下移'; dn.disabled = idx === bookmarks.length - 1
      dn.onclick = () => { [bookmarks[idx + 1], bookmarks[idx]] = [bookmarks[idx], bookmarks[idx + 1]]; persistBookmarks(); render() }
      const del = document.createElement('button')
      del.textContent = '删'; del.title = '删除'
      del.onclick = () => { bookmarks.splice(idx, 1); persistBookmarks(); render() }
      acts.append(go, up, dn, del)
      row.append(meta, acts)
      host.append(row)
    })
  }
  $('bmPlay').disabled = blocked || !bookmarks.length
  $('bmPreview').disabled = !bookmarks.length || !s?.q
  $('bmClear').disabled = !bookmarks.length
}

function appendBookmark(bm) {
  bookmarks.push(bm)
  if (bookmarks.length > 30) bookmarks.shift()
  persistBookmarks()
  render()
  const msg = `已记录书签「${bm.name}」`
  log(msg)
  notify(msg)
}

$('bmSave').onclick = () => {
  if (!s?.q) return
  const name = $('bmName').value.trim() || `姿态 ${bookmarks.length + 1}`
  appendBookmark({ name, q: s.q.map(v => +v.toFixed(2)), width: s.width == null ? null : +s.width.toFixed(1), speed: null, dwell: 0 })
  $('bmName').value = ''
}
$('bmCloseGrip').onclick = () => {
  if (!s?.q) return
  appendBookmark({ name: '闭合夹爪', q: s.q.map(v => +v.toFixed(2)), width: 0, speed: null, dwell: 0.5 })
}
$('bmOpenGrip').onclick = () => {
  if (!s?.q) return
  appendBookmark({ name: '张开夹爪', q: s.q.map(v => +v.toFixed(2)), width: 70, speed: null, dwell: 0.3 })
}
$('bmLift40').onclick = async () => {
  if (!s?.q) return
  try {
    const res = await utilApi('preview_pose', { delta: [0, 0, 40, 0, 0, 0], ref: 'tcp', q: s.q })
    if (!res.ok || !res.q) { notify(res.error || '无法计算垂直抬升 40mm 姿态'); return }
    appendBookmark({ name: '抬升 +40mm', q: res.q.map(v => +v.toFixed(2)), width: s.width == null ? null : +s.width.toFixed(1), speed: null, dwell: 0 })
  } catch (e) { notify('计算失败：' + e.message) }
}
$('bmPreview').onclick = () => startRehearsal()
$('bmPlay').onclick = () => {
  if (!bookmarks.length) return
  const loops = Math.max(1, Math.min(10, parseInt($('bmLoops').value, 10) || 1))
  runPlay(bookmarks, loops > 1 ? `姿态书签序列 (${loops}轮)` : '姿态书签序列', loops)
}
$('bmClear').onclick = () => { bookmarks = []; persistBookmarks(); render(); notify('已清空姿态书签') }
$('bmExport').onclick = () => downloadJson('PiPER-Bookmarks', bookmarks)
$('bmImport').onchange = async e => {
  const f = e.target.files?.[0]
  e.target.value = ''
  if (!f) return
  try {
    const arr = JSON.parse(await f.text())
    if (!Array.isArray(arr)) throw new Error('格式需为书签数组')
    bookmarks = arr.filter(x => x && Array.isArray(x.q) && x.q.length >= 6).slice(0, 30).map(x => ({
      name: String(x.name || '导入姿态').slice(0, 20),
      q: x.q.slice(0, 6).map(v => +Number(v).toFixed(2)),
      width: x.width == null ? null : Math.max(0, Math.min(100, +Number(x.width).toFixed(1))),
      speed: x.speed == null ? null : Math.max(5, Math.min(25, Math.round(Number(x.speed)))),
      dwell: x.dwell == null ? 0 : Math.max(0, Math.min(10, +Number(x.dwell).toFixed(1))),
    }))
    persistBookmarks()
    render()
    notify(`已导入 ${bookmarks.length} 个书签`)
  } catch (err) { notify('导入失败：' + err.message) }
}

// Diagnostics Panel
function renderKv(host, rows) {
  host.innerHTML = ''
  for (const [k, v] of rows) {
    const r = document.createElement('div')
    r.className = 'kvRow'
    const sEl = document.createElement('span')
    sEl.textContent = k
    const bEl = document.createElement('strong')
    bEl.textContent = v
    r.append(sEl, bEl)
    host.append(r)
  }
}

function renderDriverTable() {
  const tbody = $('driverTbody')
  const rows = s?.drivers || []
  if (!rows.length) {
    tbody.innerHTML = `<tr><td colspan="7" class="muted">${s?.real ? '正在等待驱动反馈…' : '连接真机后显示实时驱动遥测'}</td></tr>`
    return
  }
  tbody.innerHTML = rows.map(d =>
    `<tr><td>J${d.joint}</td><td>${d.enabled ? '✅' : '⚪'}</td>` +
    `<td>${d.voltage != null ? d.voltage.toFixed(1) + 'V' : '—'}</td>` +
    `<td>${d.driver_temp != null ? d.driver_temp.toFixed(0) + '℃' : '—'}</td>` +
    `<td>${d.motor_temp != null ? d.motor_temp.toFixed(0) + '℃' : '—'}</td>` +
    `<td>${d.current != null ? d.current.toFixed(2) + 'A' : '—'}</td>` +
    `<td>${d.healthy ? '正常' : '异常'}</td></tr>`
  ).join('')
}

async function runDiagnostics() {
  try {
    const [armD, src] = await Promise.all([utilApi('detect_arm'), vision.refreshSources()])
    const camD = src.camDiag || { available: false, devices: [] }
    const uvc = src.uvcCams || []
    $('armDiagBadge').textContent = armD.connected ? '真机已连接' : armD.detected ? '检测到 CAN 模块' : '未检测到真机'
    $('armDiagBadge').className = 'miniBadge ' + (armD.connected || armD.detected ? 'ok' : 'warn')
    const fi = armD.fw_info || {}
    renderKv($('armDiagKv'), [
      ['CAN 接口', armD.can_devices?.length ? `agx_cando ch0 (${armD.can_devices.length}个)` : '未检测到'],
      ['当前配置型号', armD.model_name || s?.model_name || 'PiPER X'],
      ['固件系列 / 节点', fi.node_type || '—'],
      ['软件固件版本', armD.fw || '—'],
      ['硬件版本', fi.hardware_version || '—'],
      ['生产日期 / 批次', fi.production_date ? `${fi.production_date} (比率 ${fi.motor_ratio_and_batch || '—'})` : '—'],
      ['CAN 帧率', s?.real ? `${s.can_fps || 0} Hz` : '模拟模式'],
    ])
    $('modelSelect').value = s?.model || armD.model || 'piper_x'
    $('modelSelect').disabled = !!s?.real
    $('applyModel').disabled = !!s?.real

    const devs = camD.devices || []
    const activeDev = camD.device || devs[0] || null
    $('camDiagBadge').textContent = camD.running ? '三流运行中' : devs.length ? `发现 ${devs.length} 台 Orbbec` : '未发现 Orbbec'
    $('camDiagBadge').className = 'miniBadge ' + (camD.running || devs.length ? 'ok' : 'warn')
    if (activeDev) {
      renderKv($('camDiagBody'), [
        ['SDK 状态', camD.available ? 'OrbbecSDK v1.10.37 已就绪' : '未找到 DLL'],
        ['相机型号', activeDev.name || 'Orbbec Camera'],
        ['序列号 (SN)', activeDev.serial || '连接后读取'],
        ['固件版本', activeDev.fw || '连接后读取'],
        ['USB 连接', activeDev.usb || '—'],
        ['VID / PID', `${activeDev.vid || '—'} / ${activeDev.pid || '—'}`],
        ['传感器列表', (camD.sensors || activeDev.sensors || []).join(' / ') || 'IR / COLOR / DEPTH'],
      ])
    } else {
      renderKv($('camDiagBody'), [
        ['SDK 状态', camD.available ? 'OrbbecSDK v1.10.37 已就绪' : '未找到 DLL'],
        ['检测结果', camD.error || '未检测到 Orbbec 深度相机，请检查 USB 连接'],
      ])
    }
    const intr = camD.intrinsics || {}
    $('camIntrBox').textContent = intr.rgb?.fx > 0
      ? `RGB/D2C: fx=${intr.rgb.fx}, fy=${intr.rgb.fy}, cx=${intr.rgb.cx}, cy=${intr.rgb.cy} (${intr.rgb.width}×${intr.rgb.height})\n` +
        `Depth/IR: fx=${intr.depth?.fx || 0}, fy=${intr.depth?.fy || 0}, cx=${intr.depth?.cx || 0}, cy=${intr.depth?.cy || 0} (${intr.depth?.width || 0}×${intr.depth?.height || 0})`
      : '开启相机后显示实测标定内参'
    $('uvcListBox').textContent = uvc.length ? uvc.map((d, i) => `${i + 1}. ${d.label || 'USB 视频设备'}`).join('\n') : '未枚举到浏览器 UVC 摄像头'
    renderDriverTable()
  } catch (e) { notify('硬件检测失败：' + e.message) }
}
$('rescanBtn').onclick = runDiagnostics
$('applyModel').onclick = () => {
  const m = $('modelSelect').value
  send('set_model', { model: m }, `切换型号配置为 ${m.toUpperCase()}`)
}

// Main UI Render Loop
function render() {
  if (!s) return
  const live = !!s.real, locked = !s.unlocked, homed = s.homed !== false
  const homing = !!s.homing, disc = !!s.disconnecting, playing = !!s.playing
  const error = !online
    ? '本机服务未连接。真机异常时请使用硬件保护。'
    : s.stopped
      ? live
        ? '已锁定并请求电子急停。请核实设备已停稳，必要时使用硬件保护，按原厂手册恢复后重新连接。'
        : '模拟已停止。点击「重置模拟」恢复。'
      : s.fault

  $('warning').hidden = !error
  $('warning').textContent = error
  if (error && lastError !== error) log(error)
  lastError = error

  if (wasHoming && !homing && homed && !error) { const done = '全部归零到位，已解锁操作'; log(done); notify(done) }
  if (wasDisconnecting && !live) { const done = '已自动回零、失能并断开真机'; log(done); notify(done) }
  if (s.notice_id && s.notice_id !== lastNoticeId) {
    lastNoticeId = s.notice_id
    if (s.notice) { log(s.notice); notify(s.notice) }
  }
  wasHoming = homing
  wasDisconnecting = disc

  const stage = s.stage ? ` · ${s.stage}` : ''
  const isWaiting = !!(s.waiting || s.moving || homing || disc || playing)

  $('mode').textContent = live ? '真机模式' : '模拟模式'
  $('mode').className = 'pill ' + (live ? 'real' : '')
  $('pillModel').textContent = live ? `${s.model_name || 'PiPER X'} · ${s.fw}` : `${s.model_name || 'PiPER X'} (${s.dof || 6}轴)`
  $('pillBus').hidden = !live
  if (live) {
    $('pillBus').textContent = `CAN 0 · ${s.enabled ?? '—'}/${s.dof || 6} 轴使能 · ${s.can_fps || 0} Hz`
  }

  $('ready').textContent = error
    ? '已暂停'
    : disc
      ? `复位中${stage}`
      : homing
        ? `归零中${stage}`
        : playing
          ? `播放中${stage}`
          : !homed
            ? '待归零'
            : locked
              ? '已锁定'
              : (s.waiting || s.moving)
                ? `等待到位${stage}`
                : '就绪'
  $('ready').className = 'pill ready' + (!locked && !error && homed && !homing && !disc && !s.waiting && !s.moving ? ' on' : '')
  $('tbProgress').hidden = !isWaiting

  const canRecover = !error || !!s.recoverable
  $('lock').textContent = live
    ? (disc ? '复位中…' : homing ? '归零中…' : !homed ? '使能并全部归零' : locked ? '使能并解锁' : '锁定操作')
    : (locked ? '解除锁定' : '锁定操作')
  $('lock').classList.toggle('accent', live && !homed && !homing && !disc && canRecover)
  $('lock').disabled = !online || busy || homing || disc || (live && !homed ? !canRecover : !!error)
  $('home').hidden = !live || !homed
  $('home').disabled = !online || busy || !canRecover || homing || disc || playing || s.moving || s.waiting
  $('disable').hidden = !live
  $('disable').disabled = !!error || busy || disc || homing || playing || !s.enabled
  $('connect').querySelector('span').textContent = live ? (disc ? '直接断开' : '断开真机') : '连接真机'
  $('connect').disabled = !online || busy || homing || playing
  $('reset').hidden = live
  $('reset').disabled = busy || !online || playing
  $('stopSeq').hidden = !playing
  $('bmSave').disabled = !online || busy || !s.q

  const fp = s.flange_pose_eff
  if (fp && fp.length === 6) {
    $('fpX').textContent = fp[0].toFixed(0)
    $('fpY').textContent = fp[1].toFixed(0)
    $('fpZ').textContent = fp[2].toFixed(0)
    $('fpRx').textContent = fp[3].toFixed(0) + '°'
    $('fpRy').textContent = fp[4].toFixed(0) + '°'
    $('fpRz').textContent = fp[5].toFixed(0) + '°'
  } else {
    ['fpX', 'fpY', 'fpZ', 'fpRx', 'fpRy', 'fpRz'].forEach(id => { $(id).textContent = '—' })
  }

  const mz = s.min_z_mm
  if (mz != null) {
    $('clearanceBadge').textContent = `离地 ${mz.toFixed(0)} mm`
    $('clearanceBadge').className = 'miniBadge ' + (mz >= 120 ? 'ok' : mz >= 40 ? 'warn' : 'err')
    scene?.setClearanceWarn?.(mz < 60 ? (mz < 25 ? 'err' : 'warn') : 'ok')
  } else {
    $('clearanceBadge').textContent = '离地 —'
    $('clearanceBadge').className = 'miniBadge'
    scene?.setClearanceWarn?.('ok')
  }

  const dWarns = s.driver_warnings || []
  $('driverAlert').hidden = !dWarns.length
  if (dWarns.length) $('driverAlert').textContent = '驱动健康提醒：' + dWarns.join(' · ')

  const blocked = !canMove()
  buildAxes()
  document.querySelectorAll('.axis').forEach((el, i) => {
    const a = s.q?.[i]
    el.querySelector('.axisVal').textContent = a == null ? '—' : `${a.toFixed(1)}°`
    const slider = el.querySelector('.winSlider')
    const num = el.querySelector('.numInput')
    if (a != null && activeEditingJoint !== i) {
      slider.value = String(Math.max(+slider.min, Math.min(+slider.max, a)))
      num.value = a.toFixed(1)
    }
    el.querySelectorAll('button, input').forEach(ctrl => { ctrl.disabled = blocked })
  })

  const rp = currentRefPose()
  const cartBlocked = blocked || (s.dof || 6) !== 6 || !rp
  document.querySelectorAll('.cartRow').forEach((el, i) => {
    const val = rp?.[i]
    el.querySelector('.cartLive').textContent = val == null ? '—' : (i < 3 ? val.toFixed(1) : val.toFixed(1) + '°')
    if (val != null && activeEditingCart !== i) cartInputs[i].value = val.toFixed(1)
    el.querySelectorAll('button, input').forEach(ctrl => { ctrl.disabled = cartBlocked })
  })
  $('cartPreview').disabled = !rp || (s.dof || 6) !== 6
  $('cartGo').disabled = cartBlocked
  document.querySelectorAll('[data-att]').forEach(b => { b.disabled = !rp || (s.dof || 6) !== 6 })
  $('bmLift40').disabled = !online || busy || !s.q || (s.dof || 6) !== 6
  $('bmCloseGrip').disabled = !online || busy || !s.q
  $('bmOpenGrip').disabled = !online || busy || !s.q

  $('width').textContent = s.width == null ? '—' : s.width.toFixed(1)
  if (s.width != null && !activeEditingGrip) {
    gSlider.value = String(Math.max(0, Math.min(100, s.width)))
    gInput.value = s.width.toFixed(1)
  }
  const gripBlocked = blocked || s.width == null
  gSlider.disabled = gripBlocked
  gInput.disabled = gripBlocked
  $('gripGo').disabled = gripBlocked
  document.querySelectorAll('[data-grip],[data-grip-set]').forEach(b => { b.disabled = gripBlocked })
  document.querySelectorAll('[data-qpose]').forEach(b => {
    b.disabled = b.dataset.qpose === 'home' && live
      ? (!online || busy || !canRecover || homing || disc || playing || s.moving || s.waiting)
      : blocked
  })

  renderDemoCards(blocked)
  renderBookmarks(blocked)
  if (!$('tab-devices').hidden) renderDriverTable()
  if (live) { $('modelSelect').disabled = true; $('applyModel').disabled = true }
  scene?.update(s.q, s.width)
  visionLink.onArmPoseUpdated()
}

// Polling & Command dispatch
function schedulePoll() {
  clearTimeout(pollTimer)
  pollTimer = setTimeout(poll, s?.waiting || s?.playing || s?.homing || s?.disconnecting ? 110 : 350)
}
async function poll() {
  if (polling || busy) { schedulePoll(); return }
  polling = true
  const n = serial
  try {
    const next = await armApi('state')
    if (n === serial) { s = next; online = true; render() }
  } catch {
    if (n === serial) { online = false; render() }
  } finally {
    polling = false
    schedulePoll()
  }
}

async function send(action, params = {}, message) {
  if (busy && !['stop', 'cancel'].includes(action)) return null
  const n = ++serial
  busy = true
  render()
  if (action === 'connect') {
    $('diagnosis').hidden = true
    $('pillBus').hidden = false
    $('pillBus').textContent = 'CAN 0 · 正在检查反馈…'
    $('tbProgress').hidden = false
  }
  try {
    const next = await armApi(action, { ...params, rev: s?.rev, ticket: s?.ticket })
    if (n !== serial) return null
    s = next
    online = true
    if (action === 'connect') {
      message = `已读到固件 ${s.fw} · ${s.q ? `关节反馈 ${s.dof || 6}/${s.dof || 6}` : '反馈异常'}`
    } else if (action === 'home' && s.homed && !s.homing) {
      message = '全部归零已完成，已解锁操作'
    } else if (action === 'disconnect' && !s.real) {
      message = params.reset === false ? '已直接断开，返回模拟模式' : '已自动回零、失能并断开真机'
    }
    if (message) log(message)
    if (message && !['jog', 'grip', 'move_joint', 'set_gripper'].includes(action)) notify(message)
    return next
  } catch (e) {
    if (n !== serial) return null
    if (!e.known) online = false
    const reason = (action === 'stop' ? '急停未确认！请使用硬件保护。' : '') + e.message
    if (action === 'connect') {
      $('detail').textContent = '连接未确认　' + reason
      $('diagnosis').hidden = false
    }
    log(reason)
    notify(reason)
    return null
  } finally {
    if (n === serial) { busy = false; render(); poll() }
  }
}

$('dismiss').onclick = () => { $('diagnosis').hidden = true }

$('connect').onclick = () => {
  if (!s?.real) {
    ask(
      '连接 PiPER X 真机',
      '请确保只接一台机械臂与原装 USB 转 CAN 模块，已退出示教并关闭原厂上位机。\n\n将查询 CAN 通道 0 与固件版本。确认工作区无人、无障碍，硬件急停可及。',
      '确认连接',
      async autoHome => {
        const next = await send('connect', { confirm: true, model: s?.model || 'piper_x' }, '真机已连接')
        if (next && next.real && autoHome && (!next.fault || next.recoverable)) {
          log('连接成功，自动启动防刮擦安全归零…')
          await send('home', { confirm: true }, '已自动启动安全归零，等待到位…')
        }
      },
      null,
      null,
      '连接成功后立即自动执行安全归零（推荐）',
      true,
    )
    return
  }
  const canReset = !s.stopped && (!s.fault || !!s.recoverable) && !s.disconnecting && !s.moving && !s.waiting
  if (canReset) {
    ask(
      '断开真机并自动复位？',
      '「回零复位并断开」将执行防刮擦分阶段路径：\n先闭合夹爪 → 原地抬高避让桌面 → 高位回正底座 → 折回 0° → 极慢速将腕部 J4 放至 34° → 柔顺阻尼卸力后失能并断开。\n\n也可选择「直接断开」。',
      '回零复位并断开', () => send('disconnect', { confirm: true, reset: true }, '正在按安全路径自动复位并断开…'),
      '直接断开', () => send('disconnect', { confirm: true, reset: false }, '已直接断开，返回模拟模式'),
    )
  } else {
    ask(
      '直接断开真机通信？',
      '将立即关闭 CAN 通信，不发送运动或失能指令。请确认机械臂处于安全状态。',
      '直接断开', () => send('disconnect', { confirm: true, reset: false }, '已直接断开，返回模拟模式'),
    )
  }
}

function askHome() {
  ask(
    '确认使能并全部归零？',
    '将使能 6 轴电机，按防刮擦分阶段路径（10% 低速）执行：\n先闭合夹爪 → 原地抬高避让桌面 → 高位回正底座 → 安全折回 0°。\n\n归零到位后自动解锁后续操作。',
    '使能并归零', () => send('home', { confirm: true }, '已启动防刮擦安全归零，等待到位…'),
  )
}

$('home').onclick = askHome
$('lock').onclick = () => {
  if (s.unlocked) return send('lock', {}, '已锁定新指令')
  if (s.real && !s.homed) return askHome()
  const go = () => send('enable', { confirm: true }, '已解锁操作')
  if (!s.real) return go()
  ask('确认使能真机？', '请核对姿态反馈与工作区安全，使能可能引起轻微动作。', '使能并解锁', go)
}
$('disable').onclick = () => ask('失能可能导致机械臂下落', '仅在机械臂已停稳、托稳且空载时操作。', '确认失能', () => send('disable', { confirm: true }, '已请求失能，请核对反馈'))

function runDemo(name, title, desc) {
  const go = () => send('demo', { name, speed: demoSpeed, confirm: true }, `开始播放：${title}`)
  if (!s?.real) return go()
  ask(`真机播放「${title}」？`, `${desc}\n\n速度：${demoSpeed}%，全程带桌面防刮擦校验。随时可点击「停止播放」或「软件急停」。`, '开始播放', go)
}
function runPlay(steps, title, loops = 1) {
  const payload = steps.map(st => ({
    name: st.name,
    q: st.q,
    width: st.width ?? null,
    speed: st.speed ?? null,
    dwell: st.dwell ?? 0,
  }))
  const go = () => send('play', { steps: payload, title, speed: demoSpeed, loops, confirm: true }, `开始执行：${title}`)
  if (!s?.real) return go()
  const loopNote = loops > 1 ? `，循环 ${loops} 次` : ''
  ask(`真机执行「${title}」？`, `将按顺序执行 ${steps.length} 个姿态点（默认速度 ${demoSpeed}%${loopNote}），自动校验桌面离地高度。\n\n随时可点击「停止播放」或按 Space 急停。`, '开始执行', go)
}

$('stopSeq').onclick = () => send('cancel', {}, '已停止动作播放')
$('stop').onclick = () => { stopRehearsal(); send('stop', {}, s?.real ? '已请求电子急停，请检查现场' : '模拟已停止') }
$('reset').onclick = () => { clearGhost(); send('reset', {}, '模拟姿态已重置') }
$('view').onclick = () => scene?.restore()

// Global safety shortcuts
window.addEventListener('keydown', e => {
  const tag = (document.activeElement?.tagName || '').toUpperCase()
  const inCtrl = ['INPUT', 'TEXTAREA', 'SELECT', 'BUTTON'].includes(tag)
  if (e.code === 'Space' && !inCtrl && !$('dialog').open) {
    e.preventDefault()
    $('stop').click()
    return
  }
  if (e.key === 'Escape') {
    if ($('dialog').open) { $('dialog').close(); return }
    if (!$('rehearsalBar').hidden) { stopRehearsal(); return }
    if (ghostActive) { clearGhost(); return }
    if (s?.playing) $('stopSeq').click()
  }
})

window.addEventListener('pagehide', () => {
  if (s?.real) sendKeepalive('lock')
  if (vision?.isDepthRunning?.()) sendKeepalive('depth_stop')
})

log('已打开 PiPER X Windows 11 工作站')
poll()
visionLink.loadHandEyeConfig()
import('./scene.js').then(m => {
  scene = m.createScene()
  scene.setTheme?.(isDark)
  visionLink.applySceneDefaults(scene)
  if (s) render()
}).catch(e => {
  console.error(e)
  $('scene').textContent = '三维预览不可用，请开启浏览器硬件加速。'
  $('view').disabled = true
})
