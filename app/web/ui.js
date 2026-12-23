import {initVision} from './vision.js'

const $ = id => document.getElementById(id)
const icons = {
  home:'M3 10.5 12 3l9 7.5V20a1 1 0 0 1-1 1h-5v-6H9v6H4a1 1 0 0 1-1-1z',
  camera:'M3 6h12v12H3zM15 10l6-4v12l-6-4',
  play:'M6 4l14 8-14 8z',
  cpu:'M9 3v3m6-3v3M9 18v3m6-3v3M3 9h3m-3 6h3m12-6h3m-3 6h3M7 7h10v10H7z',
  log:'M3 12a9 9 0 1 0 2-6L3 8m0-5v5h5m4-1v5l3 2',
  help:'M12 2a10 10 0 1 0 0 20 10 10 0 1 0 0-20zm-2.3 7.3a2.5 2.5 0 0 1 4.6 1c0 1.4-2.3 1.8-2.3 3m0 3.2h.01',
  stop:'M8 2h8l6 6v8l-6 6H8l-6-6V8zM9 9h6v6H9z',
  plug:'M8 3v5m8-5v5M5 8h14M6 8v3a6 6 0 1 0 12 0V8m-6 9v5',
  cube:'M12 2 3 7v10l9 5 9-5V7zM3 7l9 5 9-5m-9 5v10',
  rotate:'M3 11a9 9 0 1 1 2 7M3 4v7h7',
  off:'M3 3l18 18M8 6h7v7m0-3 6-4v11M3 7v11h12',
  snapshot:'M3 7h4l2-3h6l2 3h4v13H3zM8 13a4 4 0 1 0 8 0 4 4 0 1 0-8 0',
  sliders:'M3 6h4m4 0h10M3 12h11m4 0h3M3 18h4m4 0h10M7 4h4v4H7zm7 6h4v4h-4zm-7 6h4v4H7z',
  grip:'M4 4v8l5 4h6l5-4V4M4 5h4m8 0h4M9 16v4h6v-4',
  depth:'M12 3 2 8l10 5 10-5-10-5zM2 13l10 5 10-5M2 18l10 5 10-5',
  target:'M12 2v4m0 12v4M2 12h4m12 0h4M12 7a5 5 0 1 0 0 10 5 5 0 1 0 0-10z',
  focus:'M3 8V4h5m8 0h5v4M3 16v4h5m8 0h5v-4M8 12a4 4 0 1 0 8 0 4 4 0 1 0-8 0',
  bookmark:'M6 3h12v18l-6-4-6 4z',
  arm:'M4 20h12M8 20l-1-8 7-6 5 4m-2 4 4-1',
  database:'M4 6c0-1.7 3.6-3 8-3s8 1.3 8 3-3.6 3-8 3-8-1.3-8-3zm0 0v6c0 1.7 3.6 3 8 3s8-1.3 8-3V6m-16 6v6c0 1.7 3.6 3 8 3s8-1.3 8-3v-6',
  theme:'M12 3a6 6 0 0 0 9 9 9 9 0 1 1-9-9z',
}
document.querySelectorAll('[data-i]').forEach(el=>{
  const d=icons[el.dataset.i]
  if(d)el.innerHTML=`<svg width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"><path d="${d}"/></svg>`
})

// Session bootstrap
const session = location.hash.slice(1) || sessionStorage.keyForArm
if (session) sessionStorage.keyForArm = session
history.replaceState(null, '', '/')

// Theme persistence
const THEME_KEY='piperXThemeV2'
let isDark=localStorage.getItem(THEME_KEY)==='dark'
let scene=null
function applyTheme(dark){
  isDark=!!dark
  document.documentElement.dataset.theme=isDark?'dark':'light'
  localStorage.setItem(THEME_KEY,isDark?'dark':'light')
  scene?.setTheme?.(isDark)
}
applyTheme(isDark)
$('themeBtn').onclick=()=>applyTheme(!isDark)

// App state
let s=null,step=1,moveSpeed=10,demoSpeed=15
let ctrlMode='joint',cartRef='tcp',cartPosStep=10,cartRotStep=5
let busy=false,polling=false,online=false,toastTimer,pollTimer
let lastError='',lastNoticeId=0,lastBmKey='',lastAxesKey='',lastDemosKey='',wasHoming=false,wasDisconnecting=false,serial=0
let activeEditingJoint=-1,activeEditingGrip=false,activeEditingCart=-1
let lastArmDiag=null,lastCamDiag=null
let ghostActive=false,rehearsalToken=0,rehearsalRaf=0
let showFov=true,handEyeCfg=null,hoverSample=null,lockedWorldTarget=null,lastVisionPlan=null,calObsSnap=null
let recHz=5,recActive=false,recTimer=null,pcVisible=false

// Compact pure-JS FK matching app/demos.py PIPER_X_MDH for instant Eye-in-Hand coordinate display
const LOCAL_MDH=[
  [0.123,0,0,Math.PI],
  [0,0,Math.PI/2,0.13578661580515886],
  [0,0.28502999999999995,0,2.8380798966679794],
  [0,0.27364,0,0.08063421144213803],
  [0,0.07465999999999999,-Math.PI/2,Math.PI/2],
  [0.03526,0,Math.PI/2,0],
]
function mul4(a,b){
  const out=[new Array(4),new Array(4),new Array(4),new Array(4)]
  for(let i=0;i<4;i++)for(let j=0;j<4;j++){
    out[i][j]=a[i][0]*b[0][j]+a[i][1]*b[1][j]+a[i][2]*b[2][j]+a[i][3]*b[3][j]
  }
  return out
}
function camToBaseLocal(qDeg,camXyzMm,cfg){
  if(!qDeg||qDeg.length<6||!camXyzMm||camXyzMm.length!==3||!cfg?.flange_to_cam)return null
  let T=[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]
  for(let k=0;k<6;k++){
    const [d,a,alpha,off]=LOCAL_MDH[k]
    const th=(Number(qDeg[k])||0)*Math.PI/180+off
    const ct=Math.cos(th),st=Math.sin(th),ca=Math.cos(alpha),sa=Math.sin(alpha)
    T=mul4(T,[[ct,-st,0,a],[st*ca,ct*ca,-sa,-sa*d],[st*sa,ct*sa,ca,ca*d],[0,0,0,1]])
  }
  const fc=cfg.flange_to_cam
  const cr=Math.cos((fc.rx_deg||0)*Math.PI/180),sr=Math.sin((fc.rx_deg||0)*Math.PI/180)
  const cp=Math.cos((fc.ry_deg||0)*Math.PI/180),sp=Math.sin((fc.ry_deg||0)*Math.PI/180)
  const cy=Math.cos((fc.rz_deg||0)*Math.PI/180),sy=Math.sin((fc.rz_deg||0)*Math.PI/180)
  const Tfc=[
    [cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr,(fc.x_mm||0)/1000],
    [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr,(fc.y_mm||0)/1000],
    [-sp,cp*sr,cp*cr,(fc.z_mm||0)/1000],
    [0,0,0,1],
  ]
  const Tbc=mul4(T,Tfc)
  const px=camXyzMm[0]/1000,py=camXyzMm[1]/1000,pz=camXyzMm[2]/1000
  return [
    +((Tbc[0][0]*px+Tbc[0][1]*py+Tbc[0][2]*pz+Tbc[0][3])*1000).toFixed(1),
    +((Tbc[1][0]*px+Tbc[1][1]*py+Tbc[1][2]*pz+Tbc[1][3])*1000).toFixed(1),
    +((Tbc[2][0]*px+Tbc[2][1]*py+Tbc[2][2]*pz+Tbc[2][3])*1000).toFixed(1),
  ]
}
function refreshHoverReadout(){
  if(lockedWorldTarget?.baseXyz){
    const b=lockedWorldTarget.baseXyz
    $('baseCoordBox').textContent=`已锁定静止基座系：X ${b[0].toFixed(1)} · Y ${b[1].toFixed(1)} · Z ${b[2].toFixed(1)} mm`
    return
  }
  if(!hoverSample){
    $('baseCoordBox').textContent='基座系 (Eye-in-Hand)：等待目标点…'
    return
  }
  const b=camToBaseLocal(s?.q,hoverSample.camXyz,handEyeCfg)
  if(b){
    $('baseCoordBox').textContent=`实时悬停基座系：X ${b[0].toFixed(1)} · Y ${b[1].toFixed(1)} · Z ${b[2].toFixed(1)} mm`
  }else{
    $('baseCoordBox').textContent='基座系 (Eye-in-Hand)：等待 6 轴姿态反馈'
  }
}
function refreshLockedTargetUi(recomputeFromQObs=false){
  if(!lockedWorldTarget){
    $('vlTargetSummary').textContent='锁定目标：请在深度 / RGB 画面点击静止物体'
    $('vlClearTgt').hidden=true
    scene?.setTargetMarker?.(null)
    refreshHoverReadout()
    return
  }
  if(recomputeFromQObs&&lockedWorldTarget.qObs&&lockedWorldTarget.camXyz){
    lockedWorldTarget.baseXyz=camToBaseLocal(lockedWorldTarget.qObs,lockedWorldTarget.camXyz,handEyeCfg)
  }
  const c=lockedWorldTarget.camXyz
  const b=lockedWorldTarget.baseXyz
  $('vlClearTgt').hidden=false
  if(b){
    $('vlTargetSummary').textContent=`[静止锁定 · 世界坐标固定] 基座 (${b.map(v=>v.toFixed(1)).join(', ')}) mm\n观测瞬间相机 (${c.map(v=>v.toFixed(0)).join(', ')}) mm`
    scene?.setTargetMarker?.(b)
  }else{
    $('vlTargetSummary').textContent=`[已点击] 相机 (${c.map(v=>v.toFixed(0)).join(', ')}) mm（无基座解算）`
  }
  refreshHoverReadout()
}

const QUICK_POSES={
  home:{name:'归零位',q:[0,0,0,0,0,0],width:0},
  observe:{name:'高位观测',q:[0,50,-68,10,0,0],width:20},
  standby:{name:'舒适待命',q:[0,36,-62,0,26,0],width:48},
}

const BM_KEY='piperXBookmarksV1'
let bookmarks=[]
try{bookmarks=JSON.parse(localStorage.getItem(BM_KEY)||'[]');if(!Array.isArray(bookmarks))bookmarks=[]}catch{bookmarks=[]}
function persistBookmarks(){try{localStorage.setItem(BM_KEY,JSON.stringify(bookmarks))}catch{}}

const entries=[]
function renderLogEntries(){
  const q=$('logFilter').value.trim().toLowerCase()
  const host=$('history')
  host.innerHTML=''
  for(const item of entries){
    if(q && !item.msg.toLowerCase().includes(q) && !item.mode.includes(q))continue
    const line=document.createElement('div');line.className='entry'
    const t=document.createElement('time');t.textContent=item.when
    const m=document.createElement('span');m.className='modeTag';m.textContent=item.mode
    const msg=document.createElement('span');msg.textContent=item.msg
    line.append(t,m,msg);host.append(line)
  }
}
function log(msg){
  const when=new Date().toLocaleTimeString('zh-CN',{hour12:false})
  const mode=s?.real?'真机':'模拟'
  entries.unshift({when,mode,msg})
  if(entries.length>400)entries.pop()
  renderLogEntries()
}
$('logFilter').oninput=renderLogEntries

function save(name,content){
  const a=document.createElement('a')
  a.href=URL.createObjectURL(new Blob([JSON.stringify(content,null,2)],{type:'application/json'}))
  a.download=name+'-'+Date.now()+'.json';a.click()
  setTimeout(()=>URL.revokeObjectURL(a.href),5000)
}
$('export').onclick=()=>save('PiPER-Log',entries)

function notify(text){
  clearTimeout(toastTimer)
  $('toast').textContent=text;$('toast').hidden=false
  toastTimer=setTimeout(()=>$('toast').hidden=true,4200)
}

function ask(title,text,ok,fn,altText,altFn,checkboxText,checkboxDefault=true){
  const d=$('dialog')
  $('topic').textContent=title;$('message').textContent=text;$('confirm').textContent=ok
  $('cancel').hidden=!fn
  $('alt').hidden=!altText
  $('dlgCheckWrap').hidden=!checkboxText
  if(checkboxText){$('dlgCheckText').textContent=checkboxText;$('dlgCheck').checked=checkboxDefault}
  if(altText){$('alt').textContent=altText;$('alt').onclick=()=>{d.close();altFn?.()}}
  $('confirm').onclick=()=>{const chk=$('dlgCheck').checked;d.close();fn?.(chk)}
  $('cancel').onclick=()=>d.close()
  $('dialogStop').hidden=!s?.real
  $('dialogStop').onclick=()=>{d.close();$('stop').click()}
  d.showModal()
}

$('help').onclick=()=>ask(
  'PiPER X Windows 11 工作站使用指南',
  '1. 启动与归零：连接真机时默认勾选「连接后立即自动安全归零」，系统会先闭合夹爪，再沿防刮擦路径抬高并回正至 0°。\n\n'+
  '2. 精准控制：支持滑动条拖动、输入框键入目标角度（按 Enter 或点「前往」）与微调点动。每次动作到位前自动锁定下一次调节，确保安全。\n\n'+
  '3. 视觉与深度：在「视觉与深度」页选择相机，勾选 RGB / 深度 / 红外并点击「开启相机」，即可按占位布局图标自由切换视图；点击画面即可获取 3D 坐标 (X, Y, Z) mm。\n\n'+
  '4. 断开与安全：断开时可选「回零复位并断开」或「直接断开」。键盘 Space 可触发急停（非输入框焦点时），Esc 可停止预演/取消播放/清除虚影。',
  '知道了'
)

// NavigationView switching
function tab(name){
  document.querySelectorAll('.navItem').forEach(b=>b.classList.toggle('active',b.dataset.tab===name))
  document.querySelectorAll('.tabPage').forEach(sec=>sec.hidden=sec.id!=='tab-'+name)
  if(name==='devices')runDiagnostics()
  if(name==='dataset')refreshDatasetPanel()
}
document.querySelectorAll('.navItem').forEach(b=>b.onclick=()=>tab(b.dataset.tab))
$('expand').onclick=()=>tab('vision')

// Depth / utility API helper (does not consume arm tickets)
async function utilApi(action,params={}){
  const timeout=action==='depth_start'?14000:6000
  const reply=await fetch('/api',{
    method:'POST',
    headers:{'Content-Type':'application/json','X-Session':session||''},
    body:JSON.stringify({action,...params}),
    signal:AbortSignal.timeout(timeout),
  })
  const out=await reply.json()
  if(!reply.ok)throw Object.assign(new Error(out.error||'请求失败'),{known:reply.status===409})
  return out
}

const vision=initVision({
  log,save,notify,tab,session,
  depthApi:utilApi,
  onCamState:st=>{
    $('pillCam').textContent=st.label
    $('pillCam').className='pill '+(st.active?'ready on':'neutral')
  },
  onTargetSample:sample=>{
    hoverSample=sample
    refreshHoverReadout()
  },
  onTargetLock:sample=>{
    if(!sample){
      lockedWorldTarget=null
      lastVisionPlan=null
      refreshLockedTargetUi(false)
      return
    }
    const qObs=(s?.q&&s.q.length>=6)?s.q.slice(0,6):null
    const baseXyz=qObs?camToBaseLocal(qObs,sample.camXyz,handEyeCfg):null
    lockedWorldTarget={
      camXyz:sample.camXyz.slice(0,3),
      qObs,
      baseXyz,
      source:sample.source||'pin',
      pixel:sample.pixel,
    }
    lastVisionPlan=null
    refreshLockedTargetUi(false)
  },
})

function populateHandEyeInputs(cfg){
  const fc=cfg?.flange_to_cam||{}
  $('heX').value=fc.x_mm??0
  $('heY').value=fc.y_mm??-65
  $('heZ').value=fc.z_mm??35
  $('heRx').value=fc.rx_deg??-15
  $('heRy').value=fc.ry_deg??0
  $('heRz').value=fc.rz_deg??0
  $('vlApproach').value=cfg?.approach_offset_mm??60
  if(cfg?.calibrated){
    $('heStatus').textContent=`已校准（${cfg.updated_at||'已保存'}）`
  }
}
async function loadHandEyeConfig(){
  try{
    handEyeCfg=await utilApi('hand_eye_get')
    populateHandEyeInputs(handEyeCfg)
    scene?.setCameraExtrinsics?.(handEyeCfg)
    refreshLockedTargetUi(true)
  }catch{}
}
function readHandEyeInputs(){
  return {
    ...(handEyeCfg||{}),
    flange_to_cam:{
      x_mm:parseFloat($('heX').value)||0,
      y_mm:parseFloat($('heY').value)||0,
      z_mm:parseFloat($('heZ').value)||0,
      rx_deg:parseFloat($('heRx').value)||0,
      ry_deg:parseFloat($('heRy').value)||0,
      rz_deg:parseFloat($('heRz').value)||0,
    },
    approach_offset_mm:parseFloat($('vlApproach').value)||60,
  }
}
$('fovToggle').onclick=()=>{
  showFov=!showFov
  $('fovToggle').classList.toggle('accent',showFov)
  scene?.setShowFov?.(showFov)
}
$('fovToggle').classList.toggle('accent',showFov)

// 3D Point Cloud projection & PLY export
function projectPointCloudTo3d(switchHome=false){
  const stride=parseInt($('pcStride').value,10)||3
  const maxMm=parseInt($('pcMaxMm').value,10)||2500
  const useBase=$('pcFrame').value==='base'
  const fn=useBase?(pt=>camToBaseLocal(s?.q,pt,handEyeCfg)):null
  const pc=vision.buildPointCloud({stride,maxMm,camToBaseFn:fn})
  if(!pc.count){
    $('pcInfo').textContent='⚠️ '+(pc.error||'未获取到有效点云')
    notify(pc.error||'请先开启深度相机')
    return false
  }
  scene?.setPointCloud?.(pc.positions,pc.colors)
  pcVisible=true
  $('pcToggle').classList.toggle('accent',true)
  $('pcBadge').textContent=`已投射 ${pc.count} 点`
  $('pcBadge').className='miniBadge ok'
  $('pcInfo').textContent=`✅ 已投射 ${pc.count} 个彩色点（${useBase?'机械臂基座系':'相机光学系'}，降采样 ÷${stride}，量程 ≤${(maxMm/1000).toFixed(1)}m）`
  if(switchHome)tab('home')
  return true
}
function clearPointCloud3d(){
  scene?.setPointCloud?.(null,null)
  pcVisible=false
  $('pcToggle').classList.toggle('accent',false)
  $('pcBadge').textContent='未投射'
  $('pcBadge').className='miniBadge'
}
$('pcToggle').onclick=()=>{if(pcVisible)clearPointCloud3d();else projectPointCloudTo3d(false)}
$('pcProjectBtn').onclick=()=>projectPointCloudTo3d(true)
$('pcClearBtn').onclick=()=>{clearPointCloud3d();$('pcInfo').textContent='已清除 3D 视图中的点云叠加。'}
$('pcExportPlyBtn').onclick=()=>{
  const stride=parseInt($('pcStride').value,10)||2
  const maxMm=parseInt($('pcMaxMm').value,10)||2500
  const useBase=$('pcFrame').value==='base'
  const fn=useBase?(pt=>camToBaseLocal(s?.q,pt,handEyeCfg)):null
  const res=vision.exportColoredPly({stride,maxMm,camToBaseFn:fn})
  if(!res.ok){
    $('pcInfo').textContent='⚠️ '+(res.error||'导出失败')
    notify(res.error||'导出失败')
    return
  }
  const msg=`已导出彩色点云 ${res.filename}（${res.count} 点）`
  $('pcInfo').textContent='✅ '+msg
  notify(msg);log(msg)
}

// Dataset Recording & Management
function renderRecStatus(st){
  recActive=!!st.recording
  $('pillRec').hidden=!recActive
  if(recActive){
    $('pillRec').textContent=`● 录包中 ${st.frame_count}帧`
    $('recBadge').textContent=`录包中 · ${st.hz}Hz`
    $('recBadge').className='miniBadge err'
    $('recToggleBtn').textContent='停止录包并保存'
    $('recToggleBtn').classList.add('danger')
    $('recToggleBtn').classList.remove('accent')
    $('recLiveBox').textContent=`会话：${st.session_id}\n已录制 ${st.frame_count} 帧 · 时长 ${st.elapsed_s.toFixed(1)} s · 目标 ${st.task||'连续示教轨迹'}`
  }else{
    $('recBadge').textContent='待机'
    $('recBadge').className='miniBadge'
    $('recToggleBtn').textContent='开始连续录包'
    $('recToggleBtn').classList.remove('danger')
    $('recToggleBtn').classList.add('accent')
  }
  if(st.root_dir)$('recRootPath').textContent=`存储目录：${st.root_dir}`
  if(Array.isArray(st.sessions)){
    const host=$('recList');host.innerHTML=''
    if(!st.sessions.length){
      const empty=document.createElement('div');empty.className='bmEmpty'
      empty.textContent='还没有录制任何数据集。点击上方「同步拍一帧」或「开始连续录包」开始采集。'
      host.append(empty)
    }else{
      for(const item of st.sessions){
        const row=document.createElement('div');row.className='bmItem'
        const meta=document.createElement('div');meta.className='bmMeta'
        const title=document.createElement('strong')
        title.textContent=`${item.id} · ${item.task||(item.kind==='snapshot'?'快照':'录包')}`
        const mods=[]
        if(item.has_rgb)mods.push('RGB')
        if(item.has_depth)mods.push('Depth16')
        if(item.has_ir)mods.push('IR')
        if(item.has_ply)mods.push('PLY')
        const sub=document.createElement('code')
        const szTxt=item.size_kb>=1024?`${(item.size_kb/1024).toFixed(1)} MB`:`${item.size_kb.toFixed(0)} KB`
        sub.textContent=`${item.frame_count} 帧 · ${szTxt} · [${mods.join('/')||'仅关节位姿'}] · ${item.created_at}`
        meta.append(title,sub)

        const acts=document.createElement('div');acts.className='bmActs'
        const dl=document.createElement('button');dl.textContent='下载 ZIP';dl.disabled=!!item.active
        dl.onclick=async()=>{
          try{
            const r=await fetch(`/datasets/${encodeURIComponent(item.id)}.zip`,{headers:{'X-Session':session||''}})
            if(!r.ok)throw new Error(`HTTP ${r.status}`)
            const blob=await r.blob()
            const a=document.createElement('a')
            a.href=URL.createObjectURL(blob)
            a.download=item.id+'.zip'
            a.click()
            setTimeout(()=>URL.revokeObjectURL(a.href),5000)
          }catch(e){notify('下载失败：'+e.message)}
        }
        const del=document.createElement('button');del.textContent='删除';del.disabled=!!item.active
        del.onclick=()=>ask(`删除数据集「${item.id}」？`,'将永久删除该会话文件夹及内部图像/轨迹数据，无法撤销。','确认删除',async()=>{
          try{
            const nxt=await utilApi('rec_delete',{session_id:item.id})
            renderRecStatus(nxt)
            notify(`已删除 ${item.id}`)
          }catch(e){notify('删除失败：'+e.message)}
        })
        acts.append(dl,del);row.append(meta,acts);host.append(row)
      }
    }
  }
  clearTimeout(recTimer)
  if(recActive){
    recTimer=setTimeout(async()=>{
      try{renderRecStatus(await utilApi('rec_status',{list:false}))}catch{}
    },1000)
  }
}
async function refreshDatasetPanel(){
  try{
    renderRecStatus(await utilApi('rec_status',{list:true}))
  }catch(e){notify('读取数据集列表失败：'+e.message)}
}
$('recHz').querySelectorAll('button').forEach(b=>b.onclick=()=>{
  $('recHz').querySelector('.chosen').classList.remove('chosen');b.classList.add('chosen');recHz=+b.dataset.hz
})
$('recRefreshBtn').onclick=refreshDatasetPanel
$('recSnapBtn').onclick=async()=>{
  try{
    const task=$('recTask').value.trim()
    const save_ply=$('recSavePly').checked
    const res=await utilApi('rec_snapshot',{task,save_ply})
    renderRecStatus(res.status)
    const keys=Object.keys(res.files||{}).join('/')||'位姿'
    const msg=`已采集快照 ${res.session_id} #${res.frame_idx} (${keys})`
    $('recLiveBox').textContent='✅ '+msg
    notify(msg);log(msg)
  }catch(e){notify('采帧失败：'+e.message)}
}
$('recToggleBtn').onclick=async()=>{
  try{
    if(recActive){
      const st=await utilApi('rec_stop')
      renderRecStatus(st)
      $('recLiveBox').textContent='已停止并保存当前连续录包，可在下方列表下载 ZIP。'
      notify('已停止录包并保存');log('已停止数据集录包')
    }else{
      const task=$('recTask').value.trim()
      const save_images=$('recSaveImgs').checked
      const st=await utilApi('rec_start',{task,hz:recHz,save_images})
      renderRecStatus(st)
      const msg=`开始连续录包：${st.session_id} (${recHz} Hz)`
      notify(msg);log(msg)
    }
  }catch(e){notify('录包操作失败：'+e.message)}
}
$('vlView3d').onclick=()=>{tab('home');if(lockedWorldTarget?.baseXyz)scene?.setTargetMarker?.(lockedWorldTarget.baseXyz)}
$('vlClearTgt').onclick=()=>{
  lockedWorldTarget=null;lastVisionPlan=null
  refreshLockedTargetUi(false)
  $('vlStatus').textContent='已清除锁定的静止目标点。'
}
$('heSave').onclick=async()=>{
  try{
    handEyeCfg=await utilApi('hand_eye_set',{config:readHandEyeInputs()})
    populateHandEyeInputs(handEyeCfg)
    scene?.setCameraExtrinsics?.(handEyeCfg)
    refreshLockedTargetUi(true)
    $('heStatus').textContent=`外参已保存（${handEyeCfg.updated_at||''}）`
    notify('手眼外参已保存并生效')
  }catch(e){notify('保存失败：'+e.message)}
}
$('heReset').onclick=async()=>{
  try{
    const def={flange_to_cam:{x_mm:0,y_mm:-65,z_mm:35,rx_deg:-15,ry_deg:0,rz_deg:0},approach_offset_mm:60,grasp_z_offset_mm:0,min_target_z_mm:25,fov_h_deg:67,fov_v_deg:42,calibrated:false}
    handEyeCfg=await utilApi('hand_eye_set',{config:def})
    populateHandEyeInputs(handEyeCfg)
    scene?.setCameraExtrinsics?.(handEyeCfg)
    refreshLockedTargetUi(true)
    $('heStatus').textContent='已恢复默认估计外参'
    notify('已恢复默认外参')
  }catch(e){notify('重置失败：'+e.message)}
}
$('heCapObs').onclick=()=>{
  if(!lockedWorldTarget?.qObs||!lockedWorldTarget?.camXyz){
    notify('请先在深度 / RGB 画面点击锁定静止目标点')
    return
  }
  calObsSnap={q_obs:lockedWorldTarget.qObs.slice(0,6),cam_xyz_mm:lockedWorldTarget.camXyz.slice(0,3)}
  $('heCalTouch').disabled=false
  $('heStatus').textContent=`已记录观测瞬间视觉点 (${calObsSnap.cam_xyz_mm.map(v=>v.toFixed(0)).join(', ')}) mm。请手动控制夹爪尖端轻触同一物点后点②。`
}
$('heCalTouch').onclick=async()=>{
  if(!calObsSnap||!s?.q||s.q.length<6)return
  try{
    const res=await utilApi('hand_eye_calibrate_touch',{
      q_obs:calObsSnap.q_obs,
      cam_xyz_mm:calObsSnap.cam_xyz_mm,
      q_touch:s.q.slice(0,6),
      apply:true,
    })
    if(!res.ok){$('heStatus').textContent='校准失败：'+res.error;notify(res.error);return}
    handEyeCfg=res.config
    populateHandEyeInputs(handEyeCfg)
    scene?.setCameraExtrinsics?.(handEyeCfg)
    refreshLockedTargetUi(true)
    calObsSnap=null;$('heCalTouch').disabled=true
    const msg=`校准完成！误差 ${res.before_err_mm} → ${res.after_err_mm} mm（平移补偿 ${res.delta_mm.join(', ')} mm）`
    $('heStatus').textContent=msg;notify(msg);log(msg)
  }catch(e){notify('校准请求失败：'+e.message)}
}

async function planFromVision(mode){
  if(!lockedWorldTarget?.baseXyz){
    notify('请先在深度 / RGB 画面点击锁定静止物体')
    return null
  }
  const attitude=$('vlAttitude').value
  const approach_mm=parseFloat($('vlApproach').value)||60
  const grasp_width_mm=parseFloat($('vlGraspW').value)||10
  try{
    const res=await utilApi('vision_plan_target',{
      target_base_mm:lockedWorldTarget.baseXyz,
      cam_xyz_mm:lockedWorldTarget.camXyz,
      mode,
      attitude,
      approach_mm,
      grasp_width_mm,
      speed:moveSpeed,
    })
    lastVisionPlan=res
    if(!res.ok){
      $('vlStatus').textContent='⚠️ '+(res.error||'无法规划安全路径')
      notify(res.error||'无法规划安全路径')
      return null
    }
    scene?.setTargetMarker?.(lockedWorldTarget.baseXyz)
    const attLbl={vertical:'垂直下视',horizontal:'水平前伸',keep:'保持姿态'}[res.attitude_used]||res.attitude_used||''
    const stageNote=res.steps?.length>1?` · 分 ${res.steps.length} 步平稳过渡`:''
    $('vlStatus').textContent=`✅ ${mode==='pick'?'安全抓取':'预对准'}规划通过（${attLbl}${stageNote}）· 基座 (${res.target_base_mm.join(', ')}) mm · 最低离地 ${res.min_z_mm} mm`
    return res
  }catch(e){
    $('vlStatus').textContent='规划请求失败：'+e.message
    notify(e.message)
    return null
  }
}
$('vlPrevApp').onclick=async()=>{
  const res=await planFromVision('approach')
  if(!res)return
  if(res.steps?.length>1){
    startRehearsal(res.steps)
    notify('已切换到 3D 视图预演分步接近轨迹')
  }else{
    ghostActive=true
    scene?.setGhost?.(res.q_preview,s?.width)
    $('cartClearGhost').hidden=false
    tab('home')
    notify('已切换到 3D 视图显示「视觉预对准」虚影')
  }
}
$('vlExecApp').onclick=async()=>{
  const res=await planFromVision('approach')
  if(!res)return
  runPlay(res.steps,`视觉预对准 (${res.target_base_mm.map(v=>v.toFixed(0)).join(',')})`,1)
}
$('vlPrevPick').onclick=async()=>{
  const res=await planFromVision('pick')
  if(!res)return
  startRehearsal(res.steps)
}
$('vlExecPick').onclick=async()=>{
  const res=await planFromVision('pick')
  if(!res)return
  runPlay(res.steps,'视觉 4 步安全抓取',1)
}
$('vlToBm').onclick=()=>{
  if(!lastVisionPlan?.ok||!lastVisionPlan.steps?.length){
    notify('请先点击「预览接近」或「预览抓取」生成有效路径')
    return
  }
  for(const st of lastVisionPlan.steps){
    appendBookmark({name:st.name,q:st.q.slice(0,6),width:st.width??null,speed:st.speed??null,dwell:st.dwell??0})
  }
}

// Dynamic Joint Control builder (adapts to detected/selected arm model DOF & limits)
function buildAxes(){
  const dof=s?.dof||6
  const names=s?.joint_names||['底座','肩部','肘部','腕部俯仰','腕部偏航','末端旋转']
  const limits=s?.limits||[[-150,150],[0,180],[-170,0],[-89,89],[-89,89],[-165,165]]
  const key=JSON.stringify([dof,names,limits])
  if(key===lastAxesKey)return
  lastAxesKey=key
  const host=$('axes')
  host.innerHTML=''
  for(let i=0;i<dof;i++){
    const [lo,hi]=limits[i]
    const row=document.createElement('div');row.className='axis';row.dataset.j=String(i)
    row.innerHTML=
      `<div class="axisTop">`+
        `<div class="axisName"><strong>J${i+1}</strong><span>${names[i]||''}</span><small class="axisRange">${lo}° ~ ${hi}°</small></div>`+
        `<b class="axisVal">—</b>`+
      `</div>`+
      `<div class="axisControls">`+
        `<input class="winSlider" type="range" min="${lo}" max="${hi}" step="0.5" value="0" aria-label="J${i+1} 角度滑块">`+
        `<input class="numInput" type="number" min="${lo}" max="${hi}" step="0.5" value="0" aria-label="J${i+1} 目标角度">`+
        `<button class="goBtn accent">前往</button>`+
        `<button class="stepBtn" aria-label="J${i+1} 减少">−</button>`+
        `<button class="stepBtn" aria-label="J${i+1} 增加">＋</button>`+
      `</div>`
    const slider=row.querySelector('.winSlider')
    const num=row.querySelector('.numInput')
    const go=row.querySelector('.goBtn')
    const [btnMinus,btnPlus]=row.querySelectorAll('.stepBtn')

    const sendTarget=()=>{
      const val=parseFloat(num.value)
      if(!Number.isFinite(val)){notify('请输入有效角度数值');return}
      const clamped=Math.max(lo,Math.min(hi,val))
      num.value=clamped.toFixed(1);slider.value=String(clamped)
      activeEditingJoint=-1
      send('move_joint',{joint:i,target:+clamped.toFixed(2),speed:moveSpeed},`J${i+1} → ${clamped.toFixed(1)}° (速度 ${moveSpeed}%)`)
    }
    slider.onpointerdown=()=>{activeEditingJoint=i}
    slider.oninput=()=>{activeEditingJoint=i;num.value=(+slider.value).toFixed(1)}
    slider.onchange=()=>{
      if(busy||!canMove()){activeEditingJoint=-1;return}
      sendTarget()
    }
    num.onfocus=()=>{activeEditingJoint=i}
    num.onblur=()=>{if(activeEditingJoint===i)activeEditingJoint=-1}
    num.oninput=()=>{const v=parseFloat(num.value);if(Number.isFinite(v))slider.value=String(Math.max(lo,Math.min(hi,v)))}
    num.onkeydown=e=>{if(e.key==='Enter'){e.preventDefault();sendTarget()}}
    go.onclick=sendTarget
    btnMinus.onclick=()=>send('jog',{joint:i,delta:-step},`J${i+1} 点动 -${step}°`)
    btnPlus.onclick=()=>send('jog',{joint:i,delta:step},`J${i+1} 点动 +${step}°`)
    host.append(row)
  }
}

function canMove(){
  const live=!!s?.real,locked=!s?.unlocked,homed=s?.homed!==false,homing=!!s?.homing,disc=!!s?.disconnecting,playing=!!s?.playing
  const error=!online||s?.stopped||s?.fault
  return !(busy||locked||!!error||!homed||homing||disc||playing||s?.moving||s?.waiting)
}

// Gripper Slider & Numeric Input
const gSlider=$('gripSlider'),gInput=$('gripInput')
const sendGripTarget=()=>{
  const val=parseFloat(gInput.value)
  if(!Number.isFinite(val)){notify('请输入有效夹爪宽度 (0–100 mm)');return}
  const w=Math.max(0,Math.min(100,val))
  gInput.value=w.toFixed(1);gSlider.value=String(w);activeEditingGrip=false
  send('set_gripper',{width:+w.toFixed(1)},`夹爪 → ${w.toFixed(1)} mm`)
}
gSlider.onpointerdown=()=>{activeEditingGrip=true}
gSlider.oninput=()=>{activeEditingGrip=true;gInput.value=(+gSlider.value).toFixed(1)}
gSlider.onchange=()=>{if(!busy&&canMove()&&s?.width!=null)sendGripTarget();else activeEditingGrip=false}
gInput.onfocus=()=>{activeEditingGrip=true}
gInput.onblur=()=>{activeEditingGrip=false}
gInput.oninput=()=>{const v=parseFloat(gInput.value);if(Number.isFinite(v))gSlider.value=String(Math.max(0,Math.min(100,v)))}
gInput.onkeydown=e=>{if(e.key==='Enter'){e.preventDefault();sendGripTarget()}}
$('gripGo').onclick=sendGripTarget

document.querySelectorAll('[data-grip]').forEach(b=>b.onclick=()=>send('grip',{delta:+b.dataset.grip},`夹爪点动 ${b.dataset.grip} mm`))
document.querySelectorAll('[data-grip-set]').forEach(b=>b.onclick=()=>send('set_gripper',{width:+b.dataset.gripSet},`夹爪 → ${b.dataset.gripSet} mm`))

// Segmented controls
$('steps').querySelectorAll('button').forEach(b=>b.onclick=()=>{
  $('steps').querySelector('.chosen').classList.remove('chosen');b.classList.add('chosen');step=parseFloat(b.textContent)
})
$('moveSpeed').querySelectorAll('button').forEach(b=>b.onclick=()=>{
  $('moveSpeed').querySelector('.chosen').classList.remove('chosen');b.classList.add('chosen');moveSpeed=+b.dataset.spd
})
$('demoSpeed').querySelectorAll('button').forEach(b=>b.onclick=()=>{
  $('demoSpeed').querySelector('.chosen').classList.remove('chosen');b.classList.add('chosen');demoSpeed=+b.dataset.spd
})

// Cartesian XYZ/RPY Controls
const CART_AXES=[
  {key:'x',label:'X',unit:'mm',min:-550,max:550,step:1},
  {key:'y',label:'Y',unit:'mm',min:-550,max:550,step:1},
  {key:'z',label:'Z',unit:'mm',min:-50,max:650,step:1},
  {key:'rx',label:'Rx',unit:'°',min:-180,max:180,step:1},
  {key:'ry',label:'Ry',unit:'°',min:-180,max:180,step:1},
  {key:'rz',label:'Rz',unit:'°',min:-180,max:180,step:1},
]
const cartInputs=[]
function buildCartAxes(){
  const host=$('cartAxes')
  if(host.children.length)return
  CART_AXES.forEach((ax,i)=>{
    const row=document.createElement('div');row.className='cartRow'
    row.innerHTML=
      `<div class="cartLabel"><strong>${ax.label}</strong><small>${ax.unit}</small></div>`+
      `<span class="cartLive">—</span>`+
      `<input class="numInput" type="number" min="${ax.min}" max="${ax.max}" step="${ax.step}" value="0" aria-label="${ax.label} 目标${ax.unit}">`+
      `<button class="stepBtn" aria-label="${ax.label} 减少">−</button>`+
      `<button class="stepBtn" aria-label="${ax.label} 增加">＋</button>`
    const num=row.querySelector('.numInput')
    const [bMinus,bPlus]=row.querySelectorAll('.stepBtn')
    num.onfocus=()=>{activeEditingCart=i}
    num.onblur=()=>{if(activeEditingCart===i)activeEditingCart=-1}
    num.onkeydown=e=>{if(e.key==='Enter'){e.preventDefault();runCartTarget()}}
    const jog=sign=>{
      const d=[0,0,0,0,0,0]
      const amt=i<3?cartPosStep:cartRotStep
      d[i]=sign*amt
      clearGhost()
      send('move_cartesian',{delta:d,ref:cartRef,speed:moveSpeed,label:`${ax.label} ${sign>0?'+':''}${d[i]}${ax.unit}`},
        `末端 ${ax.label} ${sign>0?'+':''}${d[i]}${ax.unit}`)
    }
    bMinus.onclick=()=>jog(-1)
    bPlus.onclick=()=>jog(1)
    cartInputs.push(num)
    host.append(row)
  })
}
buildCartAxes()

function currentRefPose(){
  return cartRef==='tcp'?(s?.tcp_pose_eff||s?.flange_pose_eff):s?.flange_pose_eff
}
function readCartTarget(){
  const vals=cartInputs.map(el=>parseFloat(el.value))
  if(vals.some(v=>!Number.isFinite(v)))return null
  return vals
}
function clearGhost(){
  ghostActive=false
  scene?.setGhost?.(null,null)
  $('cartClearGhost').hidden=true
}
function setCartInfo(text,kind=''){
  const el=$('cartPreviewInfo')
  el.textContent=text
  el.className='cartPreviewInfo '+(kind||'muted')
}
async function previewCartTarget(target,label='目标位姿'){
  try{
    const res=await utilApi('preview_pose',{target,ref:cartRef,q:s?.q})
    if(res.ok&&res.q){
      ghostActive=true
      scene?.setGhost?.(res.q,s?.width)
      $('cartClearGhost').hidden=false
      setCartInfo(`✅ 虚影已更新（${label}）· 路径最低离地 ${res.min_z_mm.toFixed(0)} mm · 最大关节变化 ${res.max_jump_deg.toFixed(1)}°`,'ok')
    }else{
      if(res.q){
        ghostActive=true
        scene?.setGhost?.(res.q,s?.width)
        $('cartClearGhost').hidden=false
      }else{
        clearGhost()
      }
      setCartInfo(`⚠️ ${res.error||'无法解算该目标位姿'}`,'err')
    }
  }catch(e){
    setCartInfo('预览请求失败：'+e.message,'err')
  }
}
function runCartTarget(){
  const target=readCartTarget()
  if(!target){notify('请填写有效的 6 项目标位姿数值');return}
  clearGhost()
  send('move_cartesian',{target,ref:cartRef,speed:moveSpeed,label:'末端直达'},`末端前往 [${target.slice(0,3).map(v=>v.toFixed(0)).join(', ')}] mm`)
}

$('ctrlMode').querySelectorAll('button').forEach(b=>b.onclick=()=>{
  ctrlMode=b.dataset.mode
  $('ctrlMode').querySelectorAll('button').forEach(x=>{
    const on=x===b
    x.classList.toggle('chosen',on)
    x.setAttribute('aria-selected',on?'true':'false')
  })
  $('paneJointCtrl').hidden=ctrlMode!=='joint'
  $('paneCartCtrl').hidden=ctrlMode!=='cart'
  if(ctrlMode==='cart')render()
})
$('cartRef').querySelectorAll('button').forEach(b=>b.onclick=()=>{
  $('cartRef').querySelector('.chosen').classList.remove('chosen');b.classList.add('chosen')
  cartRef=b.dataset.ref
  activeEditingCart=-1
  render()
})
$('cartPosStep').querySelectorAll('button').forEach(b=>b.onclick=()=>{
  $('cartPosStep').querySelector('.chosen').classList.remove('chosen');b.classList.add('chosen');cartPosStep=+b.dataset.pstep
})
$('cartRotStep').querySelectorAll('button').forEach(b=>b.onclick=()=>{
  $('cartRotStep').querySelector('.chosen').classList.remove('chosen');b.classList.add('chosen');cartRotStep=+b.dataset.rstep
})
$('cartPreview').onclick=()=>{
  const target=readCartTarget()
  if(!target){notify('请填写有效的目标位姿');return}
  previewCartTarget(target,cartRef==='tcp'?'TCP':'法兰')
}
$('cartClearGhost').onclick=clearGhost
$('cartGo').onclick=runCartTarget

document.querySelectorAll('[data-att]').forEach(b=>b.onclick=()=>{
  const p=currentRefPose()
  if(!p){notify('尚未读取到有效位姿');return}
  let rz=Math.atan2(p[1],p[0])*180/Math.PI-90
  if(rz<-180)rz+=360
  if(rz>180)rz-=360
  const target=b.dataset.att==='vertical'
    ?[p[0],p[1],p[2],180,0,+rz.toFixed(1)]
    :[p[0],p[1],p[2],-90,0,+rz.toFixed(1)]
  target.forEach((v,i)=>{cartInputs[i].value=v.toFixed(1)})
  previewCartTarget(target,b.dataset.att==='vertical'?'垂直下视':'水平前伸')
})

// Quick Safe Poses
document.querySelectorAll('[data-qpose]').forEach(b=>b.onclick=()=>{
  const p=QUICK_POSES[b.dataset.qpose]
  if(!p)return
  if(b.dataset.qpose==='home'&&s?.real){askHome();return}
  runPlay([p],`快捷姿态「${p.name}」`)
})

// Demos Catalog Cards
function renderDemoCards(blocked){
  const demos=s?.demos||[]
  const key=JSON.stringify([demos.map(d=>d.id),blocked])
  if(key===lastDemosKey)return
  lastDemosKey=key
  const host=$('demoCards');host.innerHTML=''
  for(const d of demos){
    const card=document.createElement('div');card.className='demoCard'
    card.innerHTML=
      `<div class="demoCardHead"><strong>${d.name}</strong><span class="miniBadge">${d.tag||'示例'}</span></div>`+
      `<p>${d.desc}</p>`
    const btn=document.createElement('button');btn.className='accent';btn.textContent='播放示例';btn.disabled=blocked
    btn.onclick=()=>runDemo(d.id,d.name,d.desc)
    card.append(btn);host.append(card)
  }
}

// 3D Ghost Sequence Rehearsal (no hardware commands sent)
function stopRehearsal(){
  rehearsalToken++
  if(rehearsalRaf){cancelAnimationFrame(rehearsalRaf);rehearsalRaf=0}
  $('rehearsalBar').hidden=true
  clearGhost()
}
$('stopRehearsal').onclick=stopRehearsal

function startRehearsal(customSteps){
  const srcList=Array.isArray(customSteps)&&customSteps.length?customSteps:bookmarks
  if(!srcList.length||!s?.q)return
  stopRehearsal()
  const tok=++rehearsalToken
  const seq=srcList.map(bm=>({
    name:bm.name,
    q:bm.q.slice(0,6),
    width:bm.width!=null?bm.width:s.width,
    speed:bm.speed!=null?bm.speed:demoSpeed,
    dwell:bm.dwell!=null?bm.dwell:0,
  }))
  tab('home')
  $('rehearsalBar').hidden=false
  let idx=0,phase='move',fromQ=s.q.slice(0,6),fromW=s.width??48,phaseStart=performance.now(),moveDur=800
  const setupMove=()=>{
    const st=seq[idx]
    const maxDiff=Math.max(...st.q.map((v,j)=>Math.abs(v-fromQ[j])))
    moveDur=Math.max(450,Math.min(3500,(maxDiff/(Math.max(8,st.speed*1.8)))*1000))
    phase='move';phaseStart=performance.now()
    $('rehearsalText').textContent=`正在 3D 虚影预演 ${idx+1}/${seq.length} · ${st.name}（不会驱动真机）`
  }
  setupMove()
  const tick=now=>{
    if(tok!==rehearsalToken)return
    const st=seq[idx]
    if(phase==='move'){
      const t=Math.min(1,(now-phaseStart)/moveDur)
      const q=fromQ.map((v,j)=>v+(st.q[j]-v)*t)
      const w=st.width!=null?(fromW+(st.width-fromW)*t):fromW
      ghostActive=true
      scene?.setGhost?.(q,w)
      if(t>=1){
        fromQ=st.q.slice();fromW=st.width!=null?st.width:fromW
        if(st.dwell>0){
          phase='dwell';phaseStart=now
          $('rehearsalText').textContent=`3D 预演 ${idx+1}/${seq.length} · ${st.name}（停顿 ${st.dwell.toFixed(1)}s）`
        }else{
          idx++
          if(idx>=seq.length){notify('3D 虚影预演已完成');stopRehearsal();return}
          setupMove()
        }
      }
    }else{
      if(now-phaseStart>=st.dwell*1000){
        idx++
        if(idx>=seq.length){notify('3D 虚影预演已完成');stopRehearsal();return}
        setupMove()
      }
    }
    rehearsalRaf=requestAnimationFrame(tick)
  }
  rehearsalRaf=requestAnimationFrame(tick)
}

// Bookmarks
function renderBookmarks(blocked){
  const key=JSON.stringify([bookmarks,blocked])
  if(key===lastBmKey)return
  lastBmKey=key
  const host=$('bmList');host.innerHTML=''
  if(!bookmarks.length){
    const empty=document.createElement('div');empty.className='bmEmpty'
    empty.textContent='还没有姿态书签。调节好姿势后点击「记录当前姿态」，即可编排多点动作序列（支持每步宽度、速度与停顿）。'
    host.append(empty)
  }else{
    bookmarks.forEach((bm,idx)=>{
      const row=document.createElement('div');row.className='bmItem'
      const meta=document.createElement('div');meta.className='bmMeta'
      const title=document.createElement('strong');title.textContent=`${idx+1}. ${bm.name}`
      const coords=document.createElement('code')
      coords.textContent=`[${bm.q.map(v=>v.toFixed(1)+'°').join(', ')}]`
      const params=document.createElement('div');params.className='bmParams'
      const mkMini=(lbl,val,min,max,stepV,ph,onCh)=>{
        const l=document.createElement('label')
        l.append(lbl)
        const inp=document.createElement('input')
        inp.type='number';inp.className='bmMiniInput'
        inp.min=String(min);inp.max=String(max);inp.step=String(stepV);inp.placeholder=ph
        if(val!=null)inp.value=String(val)
        inp.onchange=()=>{
          const v=inp.value.trim()===''?null:parseFloat(inp.value)
          if(v!==null&&!Number.isFinite(v))return
          onCh(v===null?null:Math.max(min,Math.min(max,v)))
          persistBookmarks()
        }
        l.append(inp)
        return l
      }
      params.append(
        mkMini('夹爪',bm.width,0,100,1,'保持',v=>{bm.width=v}),
        mkMini('速度%',bm.speed,5,25,1,'全局',v=>{bm.speed=v==null?null:Math.round(v)}),
        mkMini('停顿s',bm.dwell??0,0,10,0.1,'0',v=>{bm.dwell=v==null?0:+v.toFixed(1)}),
      )
      meta.append(title,coords,params)
      const acts=document.createElement('div');acts.className='bmActs'
      const go=document.createElement('button');go.textContent='前往';go.disabled=blocked
      go.onclick=()=>runPlay([bm],`前往「${bm.name}」`,1)
      const up=document.createElement('button');up.textContent='↑';up.title='上移';up.disabled=idx===0
      up.onclick=()=>{[bookmarks[idx-1],bookmarks[idx]]=[bookmarks[idx],bookmarks[idx-1]];persistBookmarks();render()}
      const dn=document.createElement('button');dn.textContent='↓';dn.title='下移';dn.disabled=idx===bookmarks.length-1
      dn.onclick=()=>{[bookmarks[idx+1],bookmarks[idx]]=[bookmarks[idx],bookmarks[idx+1]];persistBookmarks();render()}
      const del=document.createElement('button');del.textContent='删';del.title='删除'
      del.onclick=()=>{bookmarks.splice(idx,1);persistBookmarks();render()}
      acts.append(go,up,dn,del);row.append(meta,acts);host.append(row)
    })
  }
  $('bmPlay').disabled=blocked||!bookmarks.length
  $('bmPreview').disabled=!bookmarks.length||!s?.q
  $('bmClear').disabled=!bookmarks.length
}

function appendBookmark(bm){
  bookmarks.push(bm)
  if(bookmarks.length>30)bookmarks.shift()
  persistBookmarks();render()
  const msg=`已记录书签「${bm.name}」`
  log(msg);notify(msg)
}

$('bmSave').onclick=()=>{
  if(!s?.q)return
  const name=$('bmName').value.trim()||`姿态 ${bookmarks.length+1}`
  appendBookmark({name,q:s.q.map(v=>+v.toFixed(2)),width:s.width==null?null:+s.width.toFixed(1),speed:null,dwell:0})
  $('bmName').value=''
}
$('bmCloseGrip').onclick=()=>{
  if(!s?.q)return
  appendBookmark({name:'闭合夹爪',q:s.q.map(v=>+v.toFixed(2)),width:0,speed:null,dwell:0.5})
}
$('bmOpenGrip').onclick=()=>{
  if(!s?.q)return
  appendBookmark({name:'张开夹爪',q:s.q.map(v=>+v.toFixed(2)),width:70,speed:null,dwell:0.3})
}
$('bmLift40').onclick=async()=>{
  if(!s?.q)return
  try{
    const res=await utilApi('preview_pose',{delta:[0,0,40,0,0,0],ref:'tcp',q:s.q})
    if(!res.ok||!res.q){notify(res.error||'无法计算垂直抬升 40mm 姿态');return}
    appendBookmark({name:'抬升 +40mm',q:res.q.map(v=>+v.toFixed(2)),width:s.width==null?null:+s.width.toFixed(1),speed:null,dwell:0})
  }catch(e){notify('计算失败：'+e.message)}
}
$('bmPreview').onclick=startRehearsal
$('bmPlay').onclick=()=>{
  if(!bookmarks.length)return
  const loops=Math.max(1,Math.min(10,parseInt($('bmLoops').value,10)||1))
  runPlay(bookmarks,loops>1?`姿态书签序列 (${loops}轮)`:'姿态书签序列',loops)
}
$('bmClear').onclick=()=>{bookmarks=[];persistBookmarks();render();notify('已清空姿态书签')}
$('bmExport').onclick=()=>save('PiPER-Bookmarks',bookmarks)
$('bmImport').onchange=async e=>{
  const f=e.target.files?.[0];e.target.value=''
  if(!f)return
  try{
    const arr=JSON.parse(await f.text())
    if(!Array.isArray(arr))throw new Error('格式需为书签数组')
    bookmarks=arr.filter(x=>x&&Array.isArray(x.q)&&x.q.length>=6).slice(0,30).map(x=>({
      name:String(x.name||'导入姿态').slice(0,20),
      q:x.q.slice(0,6).map(v=>+Number(v).toFixed(2)),
      width:x.width==null?null:Math.max(0,Math.min(100,+Number(x.width).toFixed(1))),
      speed:x.speed==null?null:Math.max(5,Math.min(25,Math.round(Number(x.speed)))),
      dwell:x.dwell==null?0:Math.max(0,Math.min(10,+Number(x.dwell).toFixed(1))),
    }))
    persistBookmarks();render();notify(`已导入 ${bookmarks.length} 个书签`)
  }catch(err){notify('导入失败：'+err.message)}
}

// Diagnostics Panel
function renderKv(host,rows){
  host.innerHTML=''
  for(const [k,v] of rows){
    const r=document.createElement('div');r.className='kvRow'
    const sEl=document.createElement('span');sEl.textContent=k
    const bEl=document.createElement('strong');bEl.textContent=v
    r.append(sEl,bEl);host.append(r)
  }
}

function renderDriverTable(){
  const tbody=$('driverTbody')
  const rows=s?.drivers||[]
  if(!rows.length){
    tbody.innerHTML=`<tr><td colspan="7" class="muted">${s?.real?'正在等待驱动反馈…':'连接真机后显示实时驱动遥测'}</td></tr>`
    return
  }
  tbody.innerHTML=rows.map(d=>
    `<tr>`+
    `<td>J${d.joint}</td>`+
    `<td>${d.enabled?'✅':'⚪'}</td>`+
    `<td>${d.voltage!=null?d.voltage.toFixed(1)+'V':'—'}</td>`+
    `<td>${d.driver_temp!=null?d.driver_temp.toFixed(0)+'℃':'—'}</td>`+
    `<td>${d.motor_temp!=null?d.motor_temp.toFixed(0)+'℃':'—'}</td>`+
    `<td>${d.current!=null?d.current.toFixed(2)+'A':'—'}</td>`+
    `<td>${d.healthy?'正常':'异常'}</td>`+
    `</tr>`
  ).join('')
}

async function runDiagnostics(){
  try{
    const [armD,src]=await Promise.all([
      utilApi('detect_arm'),
      vision.refreshSources(),
    ])
    const camD=src.camDiag||{available:false,devices:[]}
    const uvc=src.uvcCams||[]
    lastArmDiag=armD;lastCamDiag=camD
    $('armDiagBadge').textContent=armD.connected?'真机已连接':armD.detected?'检测到 CAN 模块':'未检测到真机'
    $('armDiagBadge').className='miniBadge '+(armD.connected||armD.detected?'ok':'warn')
    const fi=armD.fw_info||{}
    renderKv($('armDiagKv'),[
      ['CAN 接口',armD.can_devices?.length?`agx_cando ch0 (${armD.can_devices.length}个)`:'未检测到'],
      ['当前配置型号',armD.model_name||s?.model_name||'PiPER X'],
      ['固件系列 / 节点',fi.node_type||'—'],
      ['软件固件版本',armD.fw||'—'],
      ['硬件版本',fi.hardware_version||'—'],
      ['生产日期 / 批次',fi.production_date?`${fi.production_date} (比率 ${fi.motor_ratio_and_batch||'—'})`:'—'],
      ['CAN 帧率',s?.real?`${s.can_fps||0} Hz`:'模拟模式'],
    ])
    $('modelSelect').value=s?.model||armD.model||'piper_x'
    $('modelSelect').disabled=!!s?.real
    $('applyModel').disabled=!!s?.real

    const devs=camD.devices||[]
    const activeDev=camD.device||devs[0]||null
    $('camDiagBadge').textContent=camD.running?'三流运行中':devs.length?`发现 ${devs.length} 台 Orbbec`:'未发现 Orbbec'
    $('camDiagBadge').className='miniBadge '+(camD.running||devs.length?'ok':'warn')
    if(activeDev){
      renderKv($('camDiagBody'),[
        ['SDK 状态',camD.available?'OrbbecSDK v1.10.37 已就绪':'未找到 DLL'],
        ['相机型号',activeDev.name||'Orbbec Camera'],
        ['序列号 (SN)',activeDev.serial||'连接后读取'],
        ['固件版本',activeDev.fw||'连接后读取'],
        ['USB 连接',activeDev.usb||'—'],
        ['VID / PID',`${activeDev.vid||'—'} / ${activeDev.pid||'—'}`],
        ['传感器列表',(camD.sensors||activeDev.sensors||[]).join(' / ')||'IR / COLOR / DEPTH'],
      ])
    }else{
      renderKv($('camDiagBody'),[
        ['SDK 状态',camD.available?'OrbbecSDK v1.10.37 已就绪':'未找到 DLL'],
        ['检测结果',camD.error||'未检测到 Orbbec 深度相机，请检查 USB 连接'],
      ])
    }
    const intr=camD.intrinsics||{}
    $('camIntrBox').textContent=intr.rgb?.fx>0
      ?`RGB/D2C: fx=${intr.rgb.fx}, fy=${intr.rgb.fy}, cx=${intr.rgb.cx}, cy=${intr.rgb.cy} (${intr.rgb.width}×${intr.rgb.height})\n`+
       `Depth/IR: fx=${intr.depth?.fx||0}, fy=${intr.depth?.fy||0}, cx=${intr.depth?.cx||0}, cy=${intr.depth?.cy||0} (${intr.depth?.width||0}×${intr.depth?.height||0})`
      :'开启相机后显示实测标定内参'
    $('uvcListBox').textContent=uvc.length?uvc.map((d,i)=>`${i+1}. ${d.label||'USB 视频设备'}`).join('\n'):'未枚举到浏览器 UVC 摄像头'
    renderDriverTable()
  }catch(e){
    notify('硬件检测失败：'+e.message)
  }
}
$('rescanBtn').onclick=runDiagnostics
$('applyModel').onclick=()=>{
  const m=$('modelSelect').value
  send('set_model',{model:m},`切换型号配置为 ${m.toUpperCase()}`)
}

// Main UI Render Loop
function render(){
  if(!s)return
  const live=!!s.real,locked=!s.unlocked,homed=s.homed!==false,homing=!!s.homing,disc=!!s.disconnecting,playing=!!s.playing
  const error=!online?'本机服务未连接。真机异常时请使用硬件保护。':s.stopped
    ?(live?'已锁定并请求电子急停。请核实设备已停稳，必要时使用硬件保护，按原厂手册恢复后重新连接。':'模拟已停止。点击「重置模拟」恢复。')
    :s.fault

  $('warning').hidden=!error;$('warning').textContent=error
  if(error&&lastError!==error)log(error)
  lastError=error

  if(wasHoming&&!homing&&homed&&!error){
    const done='全部归零到位，已解锁操作';log(done);notify(done)
  }
  if(wasDisconnecting&&!live){
    const done='已自动回零、失能并断开真机';log(done);notify(done)
  }
  if(s.notice_id&&s.notice_id!==lastNoticeId){
    lastNoticeId=s.notice_id
    if(s.notice){log(s.notice);notify(s.notice)}
  }
  wasHoming=homing;wasDisconnecting=disc

  $('mode').textContent=live?'真机模式':'模拟模式'
  $('mode').className='pill '+(live?'real':'')
  $('pillModel').textContent=live?`${s.model_name||'PiPER X'} · ${s.fw}`:`${s.model_name||'PiPER X'} (${s.dof||6}轴)`
  $('ready').textContent=error?'已暂停':disc?'复位中':homing?'归零中':playing?'播放中':!homed?'待归零':locked?'已锁定':s.waiting||s.moving?'等待到位':'就绪'
  $('ready').className='pill ready'+((!locked&&!error&&homed&&!homing&&!disc&&!s.waiting&&!s.moving)?' on':'')

  const stage=s.stage?` · ${s.stage}`:''
  $('status').textContent=live
    ?`CAN 0 · ${s.fw||'—'} · ${s.enabled??'—'}/${s.dof||6} 轴使能 · ${s.can_fps||0} Hz`+(disc?` · 自动复位断开中${stage}`:homing?` · 安全归零中${stage}`:playing?` · 播放中${stage}`:!homed?' · 请先执行全部归零':'')
    :`模拟模式（${s.model_name||'PiPER X'}）`+(playing?` · 模拟播放中${stage}`:s.waiting?` · 模拟运动中${stage}`:' · 不向真机发送指令')

  const isWaiting=!!(s.waiting||s.moving||homing||disc||playing)
  $('waitWrap').hidden=!isWaiting
  $('waitText').textContent=disc?`自动复位断开中${stage}`:homing?`正在安全归零${stage}`:playing?`正在播放动作${stage}`:`等待上一次动作到位${stage}…`

  const canRecover=!error||!!s.recoverable
  $('lock').textContent=live?(disc?'复位中…':homing?'归零中…':!homed?'使能并全部归零':locked?'使能并解锁':'锁定操作'):(locked?'解除锁定':'锁定操作')
  $('lock').classList.toggle('accent',live&&!homed&&!homing&&!disc&&canRecover)
  $('lock').disabled=!online||busy||homing||disc||(live&&!homed?!canRecover:!!error)
  $('home').hidden=!live||!homed
  $('home').disabled=!online||busy||!canRecover||homing||disc||playing||s.moving||s.waiting
  $('disable').hidden=!live;$('disable').disabled=!!error||busy||disc||homing||playing||!s.enabled
  $('connect').querySelector('span').textContent=live?(disc?'直接断开':'断开真机'):'连接真机'
  $('connect').disabled=!online||busy||homing||playing
  $('reset').hidden=live;$('reset').disabled=busy||!online||playing
  $('stopSeq').hidden=!playing
  $('bmSave').disabled=!online||busy||!s.q

  // Flange Pose HUD & Clearance badge
  const fp=s.flange_pose_eff
  if(fp&&fp.length===6){
    $('fpX').textContent=fp[0].toFixed(0)
    $('fpY').textContent=fp[1].toFixed(0)
    $('fpZ').textContent=fp[2].toFixed(0)
    $('fpRx').textContent=fp[3].toFixed(0)+'°'
    $('fpRy').textContent=fp[4].toFixed(0)+'°'
    $('fpRz').textContent=fp[5].toFixed(0)+'°'
  }else{
    ['fpX','fpY','fpZ','fpRx','fpRy','fpRz'].forEach(id=>$(id).textContent='—')
  }
  const mz=s.min_z_mm
  if(mz!=null){
    $('clearanceBadge').textContent=`离地 ${mz.toFixed(0)} mm`
    const lvl=mz>=120?'ok':mz>=40?'warn':'err'
    $('clearanceBadge').className='miniBadge '+lvl
    scene?.setClearanceWarn?.(mz<60?(mz<25?'err':'warn'):'ok')
  }else{
    $('clearanceBadge').textContent='离地 —'
    $('clearanceBadge').className='miniBadge'
    scene?.setClearanceWarn?.('ok')
  }

  const dWarns=s.driver_warnings||[]
  $('driverAlert').hidden=!dWarns.length
  if(dWarns.length)$('driverAlert').textContent='驱动健康提醒：'+dWarns.join(' · ')

  const blocked=!canMove()
  buildAxes()
  document.querySelectorAll('.axis').forEach((el,i)=>{
    const a=s.q?.[i]
    el.querySelector('.axisVal').textContent=a==null?'—':`${a.toFixed(1)}°`
    const slider=el.querySelector('.winSlider')
    const num=el.querySelector('.numInput')
    if(a!=null&&activeEditingJoint!==i){
      slider.value=String(Math.max(+slider.min,Math.min(+slider.max,a)))
      num.value=a.toFixed(1)
    }
    el.querySelectorAll('button, input').forEach(ctrl=>ctrl.disabled=blocked)
  })

  const rp=currentRefPose()
  const cartBlocked=blocked||(s.dof||6)!==6||!rp
  document.querySelectorAll('.cartRow').forEach((el,i)=>{
    const val=rp?.[i]
    el.querySelector('.cartLive').textContent=val==null?'—':(i<3?val.toFixed(1):val.toFixed(1)+'°')
    if(val!=null&&activeEditingCart!==i){
      cartInputs[i].value=val.toFixed(1)
    }
    el.querySelectorAll('button, input').forEach(ctrl=>ctrl.disabled=cartBlocked)
  })
  $('cartPreview').disabled=!rp||(s.dof||6)!==6
  $('cartGo').disabled=cartBlocked
  document.querySelectorAll('[data-att]').forEach(b=>b.disabled=!rp||(s.dof||6)!==6)
  $('bmLift40').disabled=!online||busy||!s.q||(s.dof||6)!==6
  $('bmCloseGrip').disabled=!online||busy||!s.q
  $('bmOpenGrip').disabled=!online||busy||!s.q

  $('width').textContent=s.width==null?'—':s.width.toFixed(1)
  if(s.width!=null&&!activeEditingGrip){
    gSlider.value=String(Math.max(0,Math.min(100,s.width)))
    gInput.value=s.width.toFixed(1)
  }
  const gripBlocked=blocked||s.width==null
  gSlider.disabled=gripBlocked;gInput.disabled=gripBlocked;$('gripGo').disabled=gripBlocked
  document.querySelectorAll('[data-grip],[data-grip-set]').forEach(b=>b.disabled=gripBlocked)
  document.querySelectorAll('[data-qpose]').forEach(b=>b.disabled=b.dataset.qpose==='home'&&live?(!online||busy||!canRecover||homing||disc||playing||s.moving||s.waiting):blocked)

  renderDemoCards(blocked)
  renderBookmarks(blocked)
  if(!$('tab-devices').hidden)renderDriverTable()
  if(live){$('modelSelect').disabled=true;$('applyModel').disabled=true}
  scene?.update(s.q,s.width)
  if(!lockedWorldTarget&&hoverSample)refreshHoverReadout()
}

// Arm API & Polling
async function api(action,params){
  const reply=await fetch('/api',{
    method:'POST',
    headers:{'Content-Type':'application/json','X-Session':session||''},
    body:JSON.stringify({action,...params}),
    signal:AbortSignal.timeout(action==='connect'?24000:6000),
  })
  const out=await reply.json()
  if(!reply.ok)throw Object.assign(new Error(out.error),{known:reply.status===409})
  return out
}

function schedulePoll(){
  clearTimeout(pollTimer)
  pollTimer=setTimeout(poll,s?.waiting||s?.playing||s?.homing||s?.disconnecting?110:350)
}

async function poll(){
  if(polling||busy){schedulePoll();return}
  polling=true
  const n=serial
  try{
    const next=await api('state')
    if(n===serial){s=next;online=true;render()}
  }catch{
    if(n===serial){online=false;render()}
  }finally{polling=false;schedulePoll()}
}

async function send(action,params={},message){
  if(busy&&!['stop','cancel'].includes(action))return null
  const n=++serial
  busy=true;render()
  if(action==='connect'){
    $('diagnosis').hidden=true
    $('status').textContent='正在检查 CAN 反馈和固件版本…'
  }
  try{
    const next=await api(action,{...params,rev:s?.rev,ticket:s?.ticket})
    if(n!==serial)return null
    s=next;online=true
    if(action==='connect'){
      message=`已读到固件 ${s.fw} · ${s.q?`关节反馈 ${s.dof||6}/${s.dof||6}`:'反馈异常'}`
    }else if(action==='home'&&s.homed&&!s.homing){
      message='全部归零已完成，已解锁操作'
    }else if(action==='disconnect'&&!s.real){
      message=params.reset===false?'已直接断开，返回模拟模式':'已自动回零、失能并断开真机'
    }
    if(message)log(message)
    if(message&&!['jog','grip','move_joint','set_gripper'].includes(action))notify(message)
    return next
  }catch(e){
    if(n!==serial)return null
    if(!e.known)online=false
    const reason=(action==='stop'?'急停未确认！请使用硬件保护。':'')+e.message
    if(action==='connect'){
      $('detail').textContent='连接未确认　'+reason
      $('diagnosis').hidden=false
    }
    log(reason);notify(reason)
    return null
  }finally{
    if(n===serial){busy=false;render();poll()}
  }
}

$('dismiss').onclick=()=>$('diagnosis').hidden=true

// Connect with optional automatic safe home (Req 1 & 2 & 3)
$('connect').onclick=()=>{
  if(!s?.real){
    ask(
      '连接 PiPER X 真机',
      '请确保只接一台机械臂与原装 USB 转 CAN 模块，已退出示教并关闭原厂上位机。\n\n将查询 CAN 通道 0 与固件版本。确认工作区无人、无障碍，硬件急停可及。',
      '确认连接',
      async autoHome=>{
        const next=await send('connect',{confirm:true,model:s?.model||'piper_x'},'真机已连接')
        if(next&&next.real&&autoHome&&(!next.fault||next.recoverable)){
          log('连接成功，自动启动防刮擦安全归零…')
          await send('home',{confirm:true},'已自动启动安全归零，等待到位…')
        }
      },
      null,null,
      '连接成功后立即自动执行安全归零（推荐）',
      true
    )
    return
  }
  const canReset=!s.stopped&&(!s.fault||!!s.recoverable)&&!s.disconnecting&&!s.moving&&!s.waiting
  if(canReset){
    ask(
      '断开真机并自动复位？',
      '「回零复位并断开」将执行防刮擦分阶段路径：\n先闭合夹爪 → 原地抬高避让桌面 → 高位回正底座 → 折回 0° → 极慢速将腕部 J4 放至 34° → 柔顺阻尼卸力后失能并断开。\n\n也可选择「直接断开」。',
      '回零复位并断开',()=>send('disconnect',{confirm:true,reset:true},'正在按安全路径自动复位并断开…'),
      '直接断开',()=>send('disconnect',{confirm:true,reset:false},'已直接断开，返回模拟模式')
    )
  }else{
    ask('直接断开真机通信？','将立即关闭 CAN 通信，不发送运动或失能指令。请确认机械臂处于安全状态。',
      '直接断开',()=>send('disconnect',{confirm:true,reset:false},'已直接断开，返回模拟模式'))
  }
}

function askHome(){
  ask('确认使能并全部归零？',
    '将使能 6 轴电机，按防刮擦分阶段路径（10% 低速）执行：\n先闭合夹爪 → 原地抬高避让桌面 → 高位回正底座 → 安全折回 0°。\n\n归零到位后自动解锁后续操作。',
    '使能并归零',()=>send('home',{confirm:true},'已启动防刮擦安全归零，等待到位…'))
}

$('home').onclick=askHome
$('lock').onclick=()=>{
  if(s.unlocked)return send('lock',{},'已锁定新指令')
  if(s.real&&!s.homed)return askHome()
  const go=()=>send('enable',{confirm:true},'已解锁操作')
  if(!s.real)return go()
  ask('确认使能真机？','请核对姿态反馈与工作区安全，使能可能引起轻微动作。','使能并解锁',go)
}
$('disable').onclick=()=>ask('失能可能导致机械臂下落','仅在机械臂已停稳、托稳且空载时操作。','确认失能',()=>send('disable',{confirm:true},'已请求失能，请核对反馈'))

function runDemo(name,title,desc){
  const go=()=>send('demo',{name,speed:demoSpeed,confirm:true},`开始播放：${title}`)
  if(!s?.real)return go()
  ask(`真机播放「${title}」？`,`${desc}\n\n速度：${demoSpeed}%，全程带桌面防刮擦校验。随时可点击「停止播放」或「软件急停」。`,'开始播放',go)
}
function runPlay(steps,title,loops=1){
  const payload=steps.map(st=>({
    name:st.name,
    q:st.q,
    width:st.width??null,
    speed:st.speed??null,
    dwell:st.dwell??0,
  }))
  const go=()=>send('play',{steps:payload,title,speed:demoSpeed,loops,confirm:true},`开始执行：${title}`)
  if(!s?.real)return go()
  const loopNote=loops>1?`，循环 ${loops} 次`:''
  ask(`真机执行「${title}」？`,`将按顺序执行 ${steps.length} 个姿态点（默认速度 ${demoSpeed}%${loopNote}），自动校验桌面离地高度。\n\n随时可点击「停止播放」或按 Space 急停。`,'开始执行',go)
}

$('stopSeq').onclick=()=>send('cancel',{},'已停止动作播放')
$('stop').onclick=()=>{stopRehearsal();send('stop',{},s?.real?'已请求电子急停，请检查现场':'模拟已停止')}
$('reset').onclick=()=>{clearGhost();send('reset',{},'模拟姿态已重置')}
$('view').onclick=()=>scene?.restore()

// Keyboard safety shortcuts: Space -> E-stop (when not in form controls); Escape -> dismiss/cancel/clear
window.addEventListener('keydown',e=>{
  const tag=(document.activeElement?.tagName||'').toUpperCase()
  const inCtrl=['INPUT','TEXTAREA','SELECT','BUTTON'].includes(tag)
  if(e.code==='Space'&&!inCtrl&&!$('dialog').open){
    e.preventDefault()
    $('stop').click()
    return
  }
  if(e.key==='Escape'){
    if($('dialog').open){$('dialog').close();return}
    if(!$('rehearsalBar').hidden){stopRehearsal();return}
    if(ghostActive){clearGhost();return}
    if(s?.playing){$('stopSeq').click()}
  }
})

window.addEventListener('pagehide',()=>{
  if(s?.real)fetch('/api',{method:'POST',keepalive:true,headers:{'X-Session':session},body:'{"action":"lock"}'}).catch(()=>{})
  if(vision?.isDepthRunning?.())fetch('/api',{method:'POST',keepalive:true,headers:{'Content-Type':'application/json','X-Session':session},body:'{"action":"depth_stop"}'}).catch(()=>{})
})

log('已打开 PiPER X Windows 11 工作站')
poll()
loadHandEyeConfig()
import('./scene.js').then(m=>{
  scene=m.createScene()
  scene.setTheme?.(isDark)
  scene.setShowFov?.(showFov)
  if(handEyeCfg)scene.setCameraExtrinsics?.(handEyeCfg)
  if(s)render()
}).catch(e=>{
  console.error(e)
  $('scene').textContent='三维预览不可用，请开启浏览器硬件加速。'
  $('view').disabled=true
})
