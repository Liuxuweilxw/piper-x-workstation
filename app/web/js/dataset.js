/** Dataset recorder & 3D colored point cloud UI module. */

export function createDatasetModule({
  $,
  utilApi,
  downloadSessionZip,
  ask,
  notify,
  log,
  tab,
  vision,
  getScene,
  getCamToBaseFn,
}) {
  let recHz = 5
  let recActive = false
  let recTimer = null
  let pcVisible = false
  let pcTimer = null
  let lastPcFid = -1

  function stopPcLoop() {
    if (pcTimer) {
      clearInterval(pcTimer)
      pcTimer = null
    }
  }

  function updateLivePointCloud(force = false) {
    if (!pcVisible) return false
    if (!vision.isDepthRunning()) {
      clearPointCloud3d()
      $('pcInfo').textContent = '深度相机已关闭，已停止实时点云叠加。'
      return false
    }
    const homeVisible = !$('tab-home')?.hidden
    if (!force && (document.hidden || !homeVisible)) return false
    const fid = vision.getDepthFrameId?.() ?? -1
    if (!force && fid === lastPcFid) return false
    const stride = parseInt($('pcStride').value, 10) || 3
    const maxMm = parseInt($('pcMaxMm').value, 10) || 2500
    // Attached directly under wrist camRig in camera optical frame (meters):
    // zero per-pixel FK math, rotates/moves smoothly with the arm in real time.
    const pc = vision.buildPointCloud({ stride, maxMm, camToBaseFn: null })
    if (!pc.count) {
      if (force) {
        $('pcInfo').textContent = '⚠️ ' + (pc.error || '未获取到有效点云')
        notify(pc.error || '请先开启深度相机')
      }
      return false
    }
    lastPcFid = fid
    getScene()?.setPointCloud?.(pc.positions, pc.colors)
    $('pcBadge').textContent = `实时 ${pc.count} 点`
    $('pcBadge').className = 'miniBadge ok'
    $('pcInfo').textContent = `✅ 实时点云运行中 · ${pc.count} 点（随腕部相机实时同步，降采样 ÷${stride}，量程 ≤${(maxMm / 1000).toFixed(1)}m）`
    return true
  }

  const syncPcBtn = on => {
    const btn = $('pcToggle')
    if (!btn) return
    btn.classList.toggle('active', on)
    btn.setAttribute('aria-pressed', on ? 'true' : 'false')
  }

  function projectPointCloudTo3d(switchHome = false) {
    pcVisible = true
    lastPcFid = -1
    const ok = updateLivePointCloud(true)
    if (!ok) {
      pcVisible = false
      syncPcBtn(false)
      return false
    }
    syncPcBtn(true)
    stopPcLoop()
    pcTimer = setInterval(() => updateLivePointCloud(false), 180)
    if (switchHome) tab('home')
    return true
  }

  function clearPointCloud3d() {
    stopPcLoop()
    lastPcFid = -1
    getScene()?.setPointCloud?.(null, null)
    pcVisible = false
    syncPcBtn(false)
    $('pcBadge').textContent = '未投射'
    $('pcBadge').className = 'miniBadge'
  }

  $('pcStride').onchange = () => { if (pcVisible) { lastPcFid = -1; updateLivePointCloud(true) } }
  $('pcMaxMm').onchange = () => { if (pcVisible) { lastPcFid = -1; updateLivePointCloud(true) } }

  $('pcToggle').onclick = () => {
    if (pcVisible) clearPointCloud3d()
    else projectPointCloudTo3d(false)
  }
  $('pcProjectBtn').onclick = () => projectPointCloudTo3d(true)
  $('pcClearBtn').onclick = () => {
    clearPointCloud3d()
    $('pcInfo').textContent = '已清除 3D 视图中的点云叠加。'
  }
  $('pcExportPlyBtn').onclick = () => {
    const stride = parseInt($('pcStride').value, 10) || 2
    const maxMm = parseInt($('pcMaxMm').value, 10) || 2500
    const useBase = $('pcFrame').value === 'base'
    const fn = useBase ? getCamToBaseFn() : null
    const res = vision.exportColoredPly({ stride, maxMm, camToBaseFn: fn })
    if (!res.ok) {
      $('pcInfo').textContent = '⚠️ ' + (res.error || '导出失败')
      notify(res.error || '导出失败')
      return
    }
    const msg = `已导出彩色点云 ${res.filename}（${res.count} 点）`
    $('pcInfo').textContent = '✅ ' + msg
    notify(msg)
    log(msg)
  }

  function renderRecStatus(st) {
    recActive = !!st.recording
    $('pillRec').hidden = !recActive
    if (recActive) {
      $('pillRec').textContent = `● 录包中 ${st.frame_count}帧`
      $('recBadge').textContent = `录包中 · ${st.hz}Hz`
      $('recBadge').className = 'miniBadge err'
      $('recToggleBtn').textContent = '停止录包并保存'
      $('recToggleBtn').classList.add('danger')
      $('recToggleBtn').classList.remove('accent')
      $('recLiveBox').textContent = `会话：${st.session_id}\n已录制 ${st.frame_count} 帧 · 时长 ${st.elapsed_s.toFixed(1)} s · 目标 ${st.task || '连续示教轨迹'}`
    } else {
      $('recBadge').textContent = '待机'
      $('recBadge').className = 'miniBadge'
      $('recToggleBtn').textContent = '开始连续录包'
      $('recToggleBtn').classList.remove('danger')
      $('recToggleBtn').classList.add('accent')
    }
    if (st.root_dir) $('recRootPath').textContent = `存储目录：${st.root_dir}`
    if (Array.isArray(st.sessions)) {
      const host = $('recList')
      host.innerHTML = ''
      if (!st.sessions.length) {
        const empty = document.createElement('div')
        empty.className = 'bmEmpty'
        empty.textContent = '还没有录制任何数据集。点击上方「同步拍一帧」或「开始连续录包」开始采集。'
        host.append(empty)
      } else {
        for (const item of st.sessions) {
          const row = document.createElement('div')
          row.className = 'bmItem'
          const meta = document.createElement('div')
          meta.className = 'bmMeta'
          const title = document.createElement('strong')
          title.textContent = `${item.id} · ${item.task || (item.kind === 'snapshot' ? '快照' : '录包')}`
          const mods = []
          if (item.has_rgb) mods.push('RGB')
          if (item.has_depth) mods.push('Depth16')
          if (item.has_ir) mods.push('IR')
          if (item.has_ply) mods.push('PLY')
          const sub = document.createElement('code')
          const szTxt = item.size_kb >= 1024 ? `${(item.size_kb / 1024).toFixed(1)} MB` : `${item.size_kb.toFixed(0)} KB`
          sub.textContent = `${item.frame_count} 帧 · ${szTxt} · [${mods.join('/') || '仅关节位姿'}] · ${item.created_at}`
          meta.append(title, sub)

          const acts = document.createElement('div')
          acts.className = 'bmActs'
          const dl = document.createElement('button')
          dl.textContent = '下载 ZIP'
          dl.disabled = !!item.active
          dl.onclick = async () => {
            try {
              await downloadSessionZip(item.id)
            } catch (e) {
              notify('下载失败：' + e.message)
            }
          }
          const del = document.createElement('button')
          del.textContent = '删除'
          del.disabled = !!item.active
          del.onclick = () =>
            ask(`删除数据集「${item.id}」？`, '将永久删除该会话文件夹及内部图像/轨迹数据，无法撤销。', '确认删除', async () => {
              try {
                const nxt = await utilApi('rec_delete', { session_id: item.id })
                renderRecStatus(nxt)
                notify(`已删除 ${item.id}`)
              } catch (e) {
                notify('删除失败：' + e.message)
              }
            })
          acts.append(dl, del)
          row.append(meta, acts)
          host.append(row)
        }
      }
    }
    clearTimeout(recTimer)
    if (recActive) {
      recTimer = setTimeout(async () => {
        try {
          renderRecStatus(await utilApi('rec_status', { list: false }))
        } catch {}
      }, 1000)
    }
  }

  async function refreshDatasetPanel() {
    try {
      renderRecStatus(await utilApi('rec_status', { list: true }))
    } catch (e) {
      notify('读取数据集列表失败：' + e.message)
    }
  }

  $('recHz').querySelectorAll('button').forEach(b => {
    b.onclick = () => {
      $('recHz').querySelector('.chosen').classList.remove('chosen')
      b.classList.add('chosen')
      recHz = +b.dataset.hz
    }
  })
  $('recRefreshBtn').onclick = refreshDatasetPanel
  $('recSnapBtn').onclick = async () => {
    try {
      const task = $('recTask').value.trim()
      const save_ply = $('recSavePly').checked
      const res = await utilApi('rec_snapshot', { task, save_ply })
      renderRecStatus(res.status)
      const keys = Object.keys(res.files || {}).join('/') || '位姿'
      const msg = `已采集快照 ${res.session_id} #${res.frame_idx} (${keys})`
      $('recLiveBox').textContent = '✅ ' + msg
      notify(msg)
      log(msg)
    } catch (e) {
      notify('采帧失败：' + e.message)
    }
  }
  $('recToggleBtn').onclick = async () => {
    try {
      if (recActive) {
        const st = await utilApi('rec_stop')
        renderRecStatus(st)
        $('recLiveBox').textContent = '已停止并保存当前连续录包，可在下方列表下载 ZIP。'
        notify('已停止录包并保存')
        log('已停止数据集录包')
      } else {
        const task = $('recTask').value.trim()
        const save_images = $('recSaveImgs').checked
        const st = await utilApi('rec_start', { task, hz: recHz, save_images })
        renderRecStatus(st)
        const msg = `开始连续录包：${st.session_id} (${recHz} Hz)`
        notify(msg)
        log(msg)
      }
    } catch (e) {
      notify('录包操作失败：' + e.message)
    }
  }

  return { refreshDatasetPanel, clearPointCloud3d }
}
