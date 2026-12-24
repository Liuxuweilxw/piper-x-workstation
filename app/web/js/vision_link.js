/** Eye-in-Hand extrinsics, stationary world target locking, calibration, and vision grasp planning. */
import { camToBase } from './kinematics.js'

export function createVisionLinkModule({
  $,
  utilApi,
  notify,
  log,
  tab,
  getState,
  getScene,
  getMoveSpeed,
  showGhost,
  startRehearsal,
  runPlay,
  appendBookmark,
}) {
  let showFov = true
  let handEyeCfg = null
  let hoverSample = null
  let lockedWorldTarget = null
  let lastVisionPlan = null
  let calObsSnap = null

  function refreshHoverReadout() {
    if (lockedWorldTarget?.baseXyz) {
      const b = lockedWorldTarget.baseXyz
      $('baseCoordBox').textContent = `已锁定静止基座系：X ${b[0].toFixed(1)} · Y ${b[1].toFixed(1)} · Z ${b[2].toFixed(1)} mm`
      return
    }
    if (!hoverSample) {
      $('baseCoordBox').textContent = '基座系 (Eye-in-Hand)：等待目标点…'
      return
    }
    const b = camToBase(getState()?.q, hoverSample.camXyz, handEyeCfg)
    if (b) {
      $('baseCoordBox').textContent = `实时悬停基座系：X ${b[0].toFixed(1)} · Y ${b[1].toFixed(1)} · Z ${b[2].toFixed(1)} mm`
    } else {
      $('baseCoordBox').textContent = '基座系 (Eye-in-Hand)：等待 6 轴姿态反馈'
    }
  }

  function refreshLockedTargetUi(recomputeFromQObs = false) {
    if (!lockedWorldTarget) {
      $('vlTargetSummary').textContent = '锁定目标：请在深度 / RGB 画面点击静止物体'
      $('vlClearTgt').hidden = true
      getScene()?.setTargetMarker?.(null)
      refreshHoverReadout()
      return
    }
    if (recomputeFromQObs && lockedWorldTarget.qObs && lockedWorldTarget.camXyz) {
      lockedWorldTarget.baseXyz = camToBase(lockedWorldTarget.qObs, lockedWorldTarget.camXyz, handEyeCfg)
    }
    const c = lockedWorldTarget.camXyz
    const b = lockedWorldTarget.baseXyz
    $('vlClearTgt').hidden = false
    if (b) {
      $('vlTargetSummary').textContent = `[静止锁定 · 世界坐标固定] 基座 (${b.map(v => v.toFixed(1)).join(', ')}) mm\n观测瞬间相机 (${c.map(v => v.toFixed(0)).join(', ')}) mm`
      getScene()?.setTargetMarker?.(b)
    } else {
      $('vlTargetSummary').textContent = `[已点击] 相机 (${c.map(v => v.toFixed(0)).join(', ')}) mm（无基座解算）`
    }
    refreshHoverReadout()
  }

  function onTargetSample(sample) {
    hoverSample = sample
    refreshHoverReadout()
  }

  function onTargetLock(sample) {
    if (!sample) {
      lockedWorldTarget = null
      lastVisionPlan = null
      refreshLockedTargetUi(false)
      return
    }
    const s = getState()
    const qObs = s?.q && s.q.length >= 6 ? s.q.slice(0, 6) : null
    const baseXyz = qObs ? camToBase(qObs, sample.camXyz, handEyeCfg) : null
    lockedWorldTarget = {
      camXyz: sample.camXyz.slice(0, 3),
      qObs,
      baseXyz,
      source: sample.source || 'pin',
      pixel: sample.pixel,
    }
    lastVisionPlan = null
    refreshLockedTargetUi(false)
  }

  function populateHandEyeInputs(cfg) {
    const fc = cfg?.flange_to_cam || {}
    $('heX').value = fc.x_mm ?? 0
    $('heY').value = fc.y_mm ?? -65
    $('heZ').value = fc.z_mm ?? 35
    $('heRx').value = fc.rx_deg ?? -15
    $('heRy').value = fc.ry_deg ?? 0
    $('heRz').value = fc.rz_deg ?? 0
    $('vlApproach').value = cfg?.approach_offset_mm ?? 60
    if (cfg?.calibrated) {
      $('heStatus').textContent = `已校准（${cfg.updated_at || '已保存'}）`
    }
  }

  async function loadHandEyeConfig() {
    try {
      handEyeCfg = await utilApi('hand_eye_get')
      populateHandEyeInputs(handEyeCfg)
      getScene()?.setCameraExtrinsics?.(handEyeCfg)
      refreshLockedTargetUi(true)
    } catch {}
  }

  function readHandEyeInputs() {
    return {
      ...(handEyeCfg || {}),
      flange_to_cam: {
        x_mm: parseFloat($('heX').value) || 0,
        y_mm: parseFloat($('heY').value) || 0,
        z_mm: parseFloat($('heZ').value) || 0,
        rx_deg: parseFloat($('heRx').value) || 0,
        ry_deg: parseFloat($('heRy').value) || 0,
        rz_deg: parseFloat($('heRz').value) || 0,
      },
      approach_offset_mm: parseFloat($('vlApproach').value) || 60,
    }
  }

  const syncFovBtn = () => {
    const btn = $('fovToggle')
    if (!btn) return
    btn.classList.toggle('active', showFov)
    btn.setAttribute('aria-pressed', showFov ? 'true' : 'false')
  }
  $('fovToggle').onclick = () => {
    showFov = !showFov
    syncFovBtn()
    getScene()?.setShowFov?.(showFov)
  }
  syncFovBtn()

  $('vlView3d').onclick = () => {
    tab('home')
    if (lockedWorldTarget?.baseXyz) getScene()?.setTargetMarker?.(lockedWorldTarget.baseXyz)
  }
  $('vlClearTgt').onclick = () => {
    lockedWorldTarget = null
    lastVisionPlan = null
    refreshLockedTargetUi(false)
    $('vlStatus').textContent = '已清除锁定的静止目标点。'
  }
  $('heSave').onclick = async () => {
    try {
      handEyeCfg = await utilApi('hand_eye_set', { config: readHandEyeInputs() })
      populateHandEyeInputs(handEyeCfg)
      getScene()?.setCameraExtrinsics?.(handEyeCfg)
      refreshLockedTargetUi(true)
      $('heStatus').textContent = `外参已保存（${handEyeCfg.updated_at || ''}）`
      notify('手眼外参已保存并生效')
    } catch (e) {
      notify('保存失败：' + e.message)
    }
  }
  $('heReset').onclick = async () => {
    try {
      const def = {
        flange_to_cam: { x_mm: 0, y_mm: -65, z_mm: 35, rx_deg: -15, ry_deg: 0, rz_deg: 0 },
        approach_offset_mm: 60,
        grasp_z_offset_mm: 0,
        min_target_z_mm: 25,
        fov_h_deg: 67,
        fov_v_deg: 42,
        calibrated: false,
      }
      handEyeCfg = await utilApi('hand_eye_set', { config: def })
      populateHandEyeInputs(handEyeCfg)
      getScene()?.setCameraExtrinsics?.(handEyeCfg)
      refreshLockedTargetUi(true)
      $('heStatus').textContent = '已恢复默认估计外参'
      notify('已恢复默认外参')
    } catch (e) {
      notify('重置失败：' + e.message)
    }
  }
  $('heCapObs').onclick = () => {
    if (!lockedWorldTarget?.qObs || !lockedWorldTarget?.camXyz) {
      notify('请先在深度 / RGB 画面点击锁定静止目标点')
      return
    }
    calObsSnap = {
      q_obs: lockedWorldTarget.qObs.slice(0, 6),
      cam_xyz_mm: lockedWorldTarget.camXyz.slice(0, 3),
    }
    $('heCalTouch').disabled = false
    $('heStatus').textContent = `已记录观测瞬间视觉点 (${calObsSnap.cam_xyz_mm.map(v => v.toFixed(0)).join(', ')}) mm。请手动控制夹爪尖端轻触同一物点后点②。`
  }
  $('heCalTouch').onclick = async () => {
    const s = getState()
    if (!calObsSnap || !s?.q || s.q.length < 6) return
    try {
      const res = await utilApi('hand_eye_calibrate_touch', {
        q_obs: calObsSnap.q_obs,
        cam_xyz_mm: calObsSnap.cam_xyz_mm,
        q_touch: s.q.slice(0, 6),
        apply: true,
      })
      if (!res.ok) {
        $('heStatus').textContent = '校准失败：' + res.error
        notify(res.error)
        return
      }
      handEyeCfg = res.config
      populateHandEyeInputs(handEyeCfg)
      getScene()?.setCameraExtrinsics?.(handEyeCfg)
      refreshLockedTargetUi(true)
      calObsSnap = null
      $('heCalTouch').disabled = true
      const msg = `校准完成！误差 ${res.before_err_mm} → ${res.after_err_mm} mm（平移补偿 ${res.delta_mm.join(', ')} mm）`
      $('heStatus').textContent = msg
      notify(msg)
      log(msg)
    } catch (e) {
      notify('校准请求失败：' + e.message)
    }
  }

  async function planFromVision(mode) {
    if (!lockedWorldTarget?.baseXyz) {
      notify('请先在深度 / RGB 画面点击锁定静止物体')
      return null
    }
    const attitude = $('vlAttitude').value
    const approach_mm = parseFloat($('vlApproach').value) || 60
    const grasp_width_mm = parseFloat($('vlGraspW').value) || 10
    try {
      const res = await utilApi('vision_plan_target', {
        target_base_mm: lockedWorldTarget.baseXyz,
        cam_xyz_mm: lockedWorldTarget.camXyz,
        mode,
        attitude,
        approach_mm,
        grasp_width_mm,
        speed: getMoveSpeed(),
      })
      lastVisionPlan = res
      if (!res.ok) {
        $('vlStatus').textContent = '⚠️ ' + (res.error || '无法规划安全路径')
        notify(res.error || '无法规划安全路径')
        return null
      }
      getScene()?.setTargetMarker?.(lockedWorldTarget.baseXyz)
      const attLbl = { vertical: '垂直下视', horizontal: '水平前伸', keep: '保持姿态' }[res.attitude_used] || res.attitude_used || ''
      const stageNote = res.steps?.length > 1 ? ` · 分 ${res.steps.length} 步平稳过渡` : ''
      $('vlStatus').textContent = `✅ ${mode === 'pick' ? '安全抓取' : '预对准'}规划通过（${attLbl}${stageNote}）· 基座 (${res.target_base_mm.join(', ')}) mm · 最低离地 ${res.min_z_mm} mm`
      return res
    } catch (e) {
      $('vlStatus').textContent = '规划请求失败：' + e.message
      notify(e.message)
      return null
    }
  }

  $('vlPrevApp').onclick = async () => {
    const res = await planFromVision('approach')
    if (!res) return
    if (res.steps?.length > 1) {
      startRehearsal(res.steps)
      notify('已切换到 3D 视图预演分步接近轨迹')
    } else {
      showGhost(res.q_preview, getState()?.width)
      tab('home')
      notify('已切换到 3D 视图显示「视觉预对准」虚影')
    }
  }
  $('vlExecApp').onclick = async () => {
    const res = await planFromVision('approach')
    if (!res) return
    runPlay(res.steps, `视觉预对准 (${res.target_base_mm.map(v => v.toFixed(0)).join(',')})`, 1)
  }
  $('vlPrevPick').onclick = async () => {
    const res = await planFromVision('pick')
    if (!res) return
    startRehearsal(res.steps)
  }
  $('vlExecPick').onclick = async () => {
    const res = await planFromVision('pick')
    if (!res) return
    runPlay(res.steps, '视觉 4 步安全抓取', 1)
  }
  $('vlToBm').onclick = () => {
    if (!lastVisionPlan?.ok || !lastVisionPlan.steps?.length) {
      notify('请先点击「预览接近」或「预览抓取」生成有效路径')
      return
    }
    for (const st of lastVisionPlan.steps) {
      appendBookmark({
        name: st.name,
        q: st.q.slice(0, 6),
        width: st.width ?? null,
        speed: st.speed ?? null,
        dwell: st.dwell ?? 0,
      })
    }
  }

  function onArmPoseUpdated() {
    if (!lockedWorldTarget && hoverSample) refreshHoverReadout()
  }

  function applySceneDefaults(scene) {
    scene?.setShowFov?.(showFov)
    if (handEyeCfg) scene?.setCameraExtrinsics?.(handEyeCfg)
    if (lockedWorldTarget?.baseXyz) scene?.setTargetMarker?.(lockedWorldTarget.baseXyz)
  }

  function getCamToBaseFn() {
    return pt => camToBase(getState()?.q, pt, handEyeCfg)
  }

  return {
    loadHandEyeConfig,
    onTargetSample,
    onTargetLock,
    onArmPoseUpdated,
    applySceneDefaults,
    getCamToBaseFn,
  }
}
