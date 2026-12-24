// Largest four-connected component in a downsampled colour mask.
export function detect(p,w,h,target,threshold){
  const mask=new Uint8Array(w*h), stack=new Int32Array(w*h)
  for(let k=0;k<w*h;k++){
    let distance=0
    for(let j=0;j<3;j++)distance+=(p[k*4+j]-target[j])**2
    mask[k]=distance<=threshold**2
  }
  let best=null,largest=25
  for(let start=0;start<mask.length;start++){
    if(!mask[start])continue
    let n=1,area=0,x1=w,x2=0,y1=h,y2=0,sx=0,sy=0
    stack[0]=start;mask[start]=0
    function add(i){if(mask[i]){mask[i]=0;stack[n++]=i}}
    while(n){
      const i=stack[--n],x=i%w,y=Math.floor(i/w)
      sx+=x;sy+=y;area++
      x1=Math.min(x1,x);x2=Math.max(x2,x);y1=Math.min(y1,y);y2=Math.max(y2,y)
      if(x>0)add(i-1)
      if(x<w-1)add(i+1)
      add(i-w);add(i+w)
    }
    if(area>largest){
      largest=area
      best={x:sx/area+.5,y:sy/area+.5,left:x1,top:y1,width:x2-x1+1,height:y2-y1+1}
    }
  }
  return best
}

function svgBox(x,y,w,h,label,dashed=false){
  const fs=label.length>1?5.8:6.8
  const dash=dashed?' stroke-dasharray="1.8 1.4"':''
  return (
    `<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="1.8" fill="currentColor" fill-opacity="0.14" stroke="currentColor" stroke-width="1.2"${dash}/>`+
    `<text x="${x+w/2}" y="${y+h/2+0.4}" text-anchor="middle" dominant-baseline="central" font-size="${fs}" font-weight="700" font-family="Segoe UI,Consolas,sans-serif" fill="currentColor">${label}</text>`
  )
}

function makeSvg(inner){
  return `<svg viewBox="0 0 38 22" aria-hidden="true">${inner}</svg>`
}

/**
 * Pure helper returning context-aware placeholder layout options for any selected stream subset.
 */
export function getLayoutsForStreams({rgb=false,depth=false,ir=false}={}){
  const tags=[]
  if(rgb)tags.push('R')
  if(depth)tags.push('D')
  if(ir)tags.push('I')
  if(!tags.length)tags.push('R')

  if(tags.length===1){
    const t=tags[0]
    return [
      {id:'single',label:'单画面',title:'单画面全屏',svg:makeSvg(svgBox(1.5,1.5,35,19,t))},
    ]
  }

  if(tags.length===2){
    const [a,b]=tags
    const out=[
      {id:'split-h',label:'左右并排',title:`左右并排 (${a} | ${b})`,svg:makeSvg(svgBox(1.5,1.5,16.5,19,a)+svgBox(20,1.5,16.5,19,b))},
    ]
    if(rgb&&depth){
      out.push({
        id:'overlay',
        label:'彩深叠加',
        title:'彩色与深度叠加 (R+D)',
        svg:makeSvg(
          `<rect x="1.5" y="1.5" width="35" height="19" rx="1.8" fill="currentColor" fill-opacity="0.10" stroke="currentColor" stroke-width="1.2"/>`+
          svgBox(5,4.2,28,13.6,'R+D',true)
        ),
      })
    }
    return out
  }

  return [
    {
      id:'tri-cols',
      label:'三列并排',
      title:'三列并排 (R | D | I)',
      svg:makeSvg(svgBox(1.5,1.5,10.5,19,'R')+svgBox(13.75,1.5,10.5,19,'D')+svgBox(26,1.5,10.5,19,'I')),
    },
    {
      id:'tri-overlay',
      label:'叠加深红外',
      title:'彩深叠加 + 红外 (R+D | I)',
      svg:makeSvg(svgBox(1.5,1.5,21,19,'R+D',true)+svgBox(24.5,1.5,12,19,'I')),
    },
  ]
}

// 256-entry RGB lookup table matching the CSS .depthBar legend (near=warm, far=blue).
const DEPTH_LUT=(()=>{
  const stops=[
    [0.0,[0x90,0x0c,0x3f]],
    [0.2,[0xef,0x5a,0x29]],
    [0.4,[0xf4,0xd0,0x3f]],
    [0.6,[0x28,0xd2,0xb0]],
    [0.8,[0x34,0x78,0xf6]],
    [1.0,[0x1d,0x2b,0x64]],
  ]
  const lut=new Uint8Array(256*3)
  for(let i=0;i<256;i++){
    const t=i/255
    let s0=stops[0],s1=stops[stops.length-1]
    for(let k=0;k<stops.length-1;k++){
      if(t>=stops[k][0]&&t<=stops[k+1][0]){s0=stops[k];s1=stops[k+1];break}
    }
    const f=(t-s0[0])/(s1[0]-s0[0]||1)
    for(let c=0;c<3;c++)lut[i*3+c]=Math.round(s0[1][c]+(s1[1][c]-s0[1][c])*f)
  }
  return lut
})()

const DEPTH_MIN_MM=200

function canvasNormCoords(canvas,e){
  const rect=canvas.getBoundingClientRect()
  const rw=rect.width,rh=rect.height
  if(!rw||!rh||!canvas.width||!canvas.height)return null
  const aspect=canvas.width/canvas.height
  let dw=rw,dh=rh,ox=0,oy=0
  if(rw/rh>aspect){dw=rh*aspect;ox=(rw-dw)/2}
  else{dh=rw/aspect;oy=(rh-dh)/2}
  const cx=e.clientX-rect.left-ox
  const cy=e.clientY-rect.top-oy
  if(cx<0||cy<0||cx>dw||cy>dh)return null
  return {nx:cx/dw,ny:cy/dh}
}

function mirrorCanvas(src,dst){
  if(!dst||src.width===0||src.height===0)return
  if(dst.width!==src.width||dst.height!==src.height){dst.width=src.width;dst.height=src.height}
  dst.getContext('2d').drawImage(src,0,0)
}

function isOrbbecUvcLabel(label){
  const low=(label||'').toLowerCase()
  return low.includes('2bc5')||low.includes('dabai')||low.includes('orbbec')
}

export function initVision({notify,save,log,tab,session,depthApi,onCamState,onTargetSample,onTargetLock}){
  const $=id=>document.getElementById(id)
  const video=document.querySelector('video')
  const frameEl=$('camFrame')
  const sourceSel=$('cameraSource')
  const chkRgb=$('chkRgb'),chkDepth=$('chkDepth'),chkIr=$('chkIr')
  const chipDepth=$('chipDepth'),chipIr=$('chipIr')
  const layoutPicker=$('layoutPicker')
  const paneRgb=$('paneRgb'),paneDepth=$('paneDepth'),paneIr=$('paneIr'),rgbWait=$('rgbWait'),rgbTag=$('rgbTag'),depthTag=$('depthTag'),irTag=$('irTag')
  const depthBar=$('depthBar')
  const canvas=$('pixels'),ctx=canvas.getContext('2d')
  const depthCanvas=$('depthCanvas'),dctx=depthCanvas.getContext('2d')
  const irCanvas=$('irCanvas'),ictx=irCanvas.getContext('2d')
  const miniWrap=$('miniCanvasWrap')
  const miniRgb=$('miniRgb'),miniDepth=$('miniDepth'),miniIr=$('miniIr'),miniEmpty=$('miniEmpty')

  const raw=document.createElement('canvas'),source=raw.getContext('2d',{willReadFrequently:true})
  const heat=document.createElement('canvas'),hctx=heat.getContext('2d')
  const irOff=document.createElement('canvas'),irOctx=irOff.getContext('2d')
  const small=document.createElement('canvas'),sample=small.getContext('2d',{willReadFrequently:true})

  let stream=null,rgb=null,result=null,seq=0
  let depthActive=false,depthBusy=false,depthSeq=0,depthLoopTimer=null,depthInfo=null,metaTimer=null,depthStartedAt=0
  let depthBuf=null,depthMeta=null,heatImg=null,hasDepthColor=false
  let irBuf=null,irMeta=null,irImg=null,hasIr=false
  let lastColorFid=-1,lastDepthFid=-1,lastIrFid=-1,pinnedPt=null,hoverPt=null
  let lastLockedTarget=null
  let orbbecSel={rgb:true,depth:true,ir:true}
  let layoutPrefs={}
  let lastLayoutKey=''
  let currentLayout='tri-cols'

  function isOrbbecSource(){
    return !sourceSel.value||sourceSel.value==='orbbec'
  }

  function getSelectedStreams(){
    if(!isOrbbecSource())return {rgb:true,depth:false,ir:false}
    return {rgb:!!chkRgb.checked,depth:!!chkDepth.checked,ir:!!chkIr.checked}
  }

  function comboKey(sel){
    return (sel.rgb?'R':'')+(sel.depth?'D':'')+(sel.ir?'I':'')||'R'
  }

  function activeLayoutFor(sel){
    const layouts=getLayoutsForStreams(sel)
    const key=comboKey(sel)
    const saved=layoutPrefs[key]
    const found=layouts.find(l=>l.id===saved)
    const chosen=found?found.id:layouts[0].id
    layoutPrefs[key]=chosen
    currentLayout=chosen
    return {layouts,chosen,key}
  }

  function renderLayoutPicker(sel){
    const {layouts,chosen,key}=activeLayoutFor(sel)
    const rKey=key+':'+chosen
    if(rKey===lastLayoutKey)return chosen
    lastLayoutKey=rKey
    layoutPicker.replaceChildren()
    for(const item of layouts){
      const btn=document.createElement('button')
      btn.type='button'
      btn.className='layoutBtn'+(item.id===chosen?' active':'')
      btn.title=item.title
      btn.setAttribute('role','radio')
      btn.setAttribute('aria-label',item.label)
      btn.setAttribute('aria-checked',item.id===chosen?'true':'false')
      btn.innerHTML=item.svg
      btn.onclick=()=>{
        layoutPrefs[key]=item.id
        currentLayout=item.id
        syncLayout()
        draw()
      }
      layoutPicker.append(btn)
    }
    return chosen
  }

  function syncCapabilityControls(){
    const isOb=isOrbbecSource()
    if(!isOb){
      chkRgb.checked=true
      chkDepth.checked=false;chkIr.checked=false
      chkRgb.disabled=depthBusy
      chkDepth.disabled=true;chkIr.disabled=true
      chipDepth.title='标准 USB 摄像头仅支持 RGB 彩色流'
      chipIr.title='标准 USB 摄像头仅支持 RGB 彩色流'
    }else{
      chkRgb.disabled=depthBusy
      chkDepth.disabled=depthBusy;chkIr.disabled=depthBusy
      chipDepth.title=''
      chipIr.title=''
      if(!chkRgb.checked&&!chkDepth.checked&&!chkIr.checked){
        chkRgb.checked=orbbecSel.rgb||true
        chkDepth.checked=orbbecSel.depth
        chkIr.checked=orbbecSel.ir
      }
    }
    sourceSel.disabled=depthBusy
    $('alignMode').disabled=depthBusy
    const sel=getSelectedStreams()
    $('alignField').hidden=!(isOb&&sel.rgb&&sel.depth)
    $('rangeField').hidden=!(isOb&&sel.depth)
    $('irGainField').hidden=!(isOb&&sel.ir)
    return sel
  }

  function clearCanvases(){
    raw.width=0;raw.height=0
    heat.width=0;heat.height=0;heatImg=null
    irOff.width=0;irOff.height=0;irImg=null
    canvas.width=0;canvas.height=0
    depthCanvas.width=0;depthCanvas.height=0
    irCanvas.width=0;irCanvas.height=0
    miniRgb.width=0;miniRgb.height=0
    miniDepth.width=0;miniDepth.height=0
    miniIr.width=0;miniIr.height=0
    hasDepthColor=false;hasIr=false
  }

  function emitCamState(){
    const sel=getSelectedStreams()
    const parts=[]
    if(sel.rgb)parts.push('RGB')
    if(sel.depth)parts.push('深度')
    if(sel.ir)parts.push('红外')
    const label=depthActive
      ?((depthInfo?.device?.name||'DaBai')+' · '+(parts.join('+')||'连接中'))
      :stream?'USB 彩色'
      :'相机未开启'
    onCamState?.({active:depthActive||!!stream,depthActive,label,info:depthInfo})
  }

  function sampleDepthAt(nx,ny,radius=2){
    if(!depthBuf||!depthMeta||!depthMeta.w||!depthMeta.h)return {valid:false}
    const {w,h,scale,aligned,fx,fy,cx,cy,intrW,intrH}=depthMeta
    const iu=Math.max(0,Math.min(w-1,Math.round(nx*(w-1))))
    const iv=Math.max(0,Math.min(h-1,Math.round(ny*(h-1))))
    const vals=[]
    const x0=Math.max(0,iu-radius),x1=Math.min(w-1,iu+radius)
    const y0=Math.max(0,iv-radius),y1=Math.min(h-1,iv+radius)
    for(let y=y0;y<=y1;y++){
      const row=y*w
      for(let x=x0;x<=x1;x++){
        const rv=depthBuf[row+x]
        if(rv>0){
          const mm=rv*scale
          if(mm>=50&&mm<=10000)vals.push(mm)
        }
      }
    }
    if(!vals.length)return {valid:false,u:iu,v:iv,aligned}
    vals.sort((a,b)=>a-b)
    const mid=vals.length>>1
    const z=(vals.length&1)?vals[mid]:0.5*(vals[mid-1]+vals[mid])
    let efx=fx,efy=fy,ecx=cx,ecy=cy
    if(intrW>0&&intrH>0&&(intrW!==w||intrH!==h)){
      const sx=w/intrW,sy=h/intrH
      efx*=sx;ecx*=sx;efy*=sy;ecy*=sy
    }
    const x_mm=(efx>0&&efy>0)?+(((iu-ecx)*z/efx).toFixed(1)):null
    const y_mm=(efx>0&&efy>0)?+(((iv-ecy)*z/efy).toFixed(1)):null
    return {valid:true,u:iu,v:iv,depth_mm:+z.toFixed(1),x_mm,y_mm,samples:vals.length,aligned}
  }

  function updateDepthCard(pt){
    const alignLabel=depthInfo?.align==='hw'?'HW对齐':depthInfo?.align==='sw'?'SW对齐':'未对齐'
    const fpsStr=depthInfo?.fps?(' · '+depthInfo.fps+'fps'):''
    const nameStr=depthInfo?.device?.name||'DaBai'
    $('depthMeta').textContent=depthActive?(nameStr+' · '+alignLabel+fpsStr):'未开启'
    $('depthMeta').className='miniBadge'+(depthActive?' ok':'')
    if(depthInfo?.intrinsics?.rgb?.fx>0){
      const r=depthInfo.intrinsics.rgb,d=depthInfo.intrinsics.depth||{}
      $('depthIntr').textContent=
        `RGB  fx=${r.fx} fy=${r.fy} cx=${r.cx} cy=${r.cy} (${r.width}×${r.height})\n`+
        `DEP  fx=${d.fx||0} fy=${d.fy||0} cx=${d.cx||0} cy=${d.cy||0} (${d.width||0}×${d.height||0})`
    }else if(!depthActive){
      $('depthIntr').textContent='内参：等待开启深度相机…'
    }
    if(!depthActive||!pt||!depthMeta){
      $('dPixel').textContent='—';$('dZ').textContent='—';$('dX').textContent='—';$('dY').textContent='—'
      const msEl=$('miniDepthSample');if(msEl)msEl.textContent=depthActive&&depthMeta?'点击视觉页测距':'—'
      onTargetSample?.(null)
      return
    }
    const m=sampleDepthAt(pt.nx,pt.ny)
    $('dPixel').textContent=m.u!=null?('('+m.u+', '+m.v+')'):'—'
    if(m.valid){
      $('dZ').textContent=m.depth_mm.toFixed(1)+' mm'
      $('dX').textContent=m.x_mm!=null?(m.x_mm.toFixed(1)+' mm'):'无内参'
      $('dY').textContent=m.y_mm!=null?(m.y_mm.toFixed(1)+' mm'):'无内参'
      const msEl=$('miniDepthSample');if(msEl)msEl.textContent='中心/锁定 Z = '+m.depth_mm.toFixed(0)+' mm'
      if(m.x_mm!=null&&m.y_mm!=null){
        onTargetSample?.({camXyz:[m.x_mm,m.y_mm,m.depth_mm],pixel:[m.u,m.v],source:pinnedPt?'pin':'hover'})
      }
    }else{
      $('dZ').textContent='无效';$('dX').textContent='—';$('dY').textContent='—'
      const msEl=$('miniDepthSample');if(msEl)msEl.textContent='Z = 无效'
      onTargetSample?.(null)
    }
  }

  function updateRgbWait(showRgb){
    if(!rgbWait)return
    if(!depthActive||!showRgb||hasDepthColor){
      rgbWait.hidden=true
      return
    }
    rgbWait.hidden=false
    const elapsed=performance.now()-depthStartedAt
    rgbWait.textContent=elapsed>2500
      ?'RGB 彩色流暂无图像（请确认没有其他程序占用相机，或重新开启相机）'
      :'正在等待 RGB 彩色帧…'
  }

  function syncLayout(){
    const has=!!stream||depthActive
    const sel=syncCapabilityControls()
    const layout=renderLayoutPicker(sel)
    const isOverlay=layout==='overlay'||layout==='tri-overlay'

    const maxM=(+$('depthRange').value||3000)/1000
    $('dBarMin').textContent='0.2m'
    $('dBarMax').textContent=maxM.toFixed(1)+'m'

    $('empty').hidden=has
    $('openCam').querySelector('span').textContent=has?'关闭相机':'开启相机'
    $('openCam').classList.toggle('accent',!has)
    $('miniOpenCam').textContent=has?'关闭相机':'开启相机'
    $('miniOpenCam').classList.toggle('accent',!has)

    let showRgb=false,showDepth=false,showIr=false
    if(!has){
      paneRgb.hidden=true;paneDepth.hidden=true;paneIr.hidden=true
      depthBar.hidden=true
      frameEl.className='camFrame layout-'+layout
    }else if(!depthActive){
      showRgb=true
      paneRgb.hidden=false;paneDepth.hidden=true;paneIr.hidden=true
      rgbTag.textContent='RGB 彩色'
      depthBar.hidden=true
      frameEl.className='camFrame layout-single'
    }else{
      showRgb=sel.rgb
      showDepth=sel.depth&&!isOverlay
      showIr=sel.ir
      paneRgb.hidden=!showRgb
      paneDepth.hidden=!showDepth
      paneIr.hidden=!showIr
      rgbTag.textContent=isOverlay?'RGB + Depth 叠加':'RGB 彩色'
      frameEl.className='camFrame layout-'+layout
      if(isOverlay&&sel.depth){
        paneRgb.append(depthBar)
        depthBar.hidden=false
      }else if(showDepth){
        paneDepth.append(depthBar)
        depthBar.hidden=false
      }else{
        depthBar.hidden=true
      }
    }

    updateRgbWait(showRgb)

    const canShot=(showRgb&&(stream||(depthActive&&hasDepthColor)))
      ||(depthActive&&sel.depth&&!!depthMeta)
      ||(depthActive&&showIr&&hasIr)
    $('shot').disabled=!canShot

    // Mini dashboard preview matches selected visible streams
    const showMiniRgb=has&&showRgb&&(hasDepthColor||!!stream)
    const showMiniDepth=depthActive&&sel.depth&&!!depthMeta
    const showMiniIr=depthActive&&showIr&&hasIr
    const miniCount=(showMiniRgb?1:0)+(showMiniDepth?1:0)+(showMiniIr?1:0)
    miniEmpty.hidden=has
    miniRgb.hidden=!showMiniRgb
    miniDepth.hidden=!showMiniDepth
    miniIr.hidden=!showMiniIr
    if(miniWrap){
      miniWrap.className='miniCanvasWrap cols-'+Math.max(1,miniCount||1)
    }

    updateDepthCard(pinnedPt||hoverPt||(depthActive&&depthMeta?{nx:0.5,ny:0.5}:null))
    emitCamState()
  }

  function status(message){
    syncLayout()
    const ciEl=$('camInfo');if(ciEl)ciEl.textContent=message
    const mcEl=$('miniCamInfo');if(mcEl)mcEl.textContent=message
  }

  function clear(){
    rgb=result=null;pinnedPt=null;lastLockedTarget=null
    $('save').disabled=true
    const lb=$('lockBlobBtn');if(lb)lb.disabled=true
    $('sample').textContent='未取样';$('result').textContent='等待目标'
    $('sample').style.borderLeft=''
    onTargetLock?.(null)
    updateDepthCard(hoverPt)
  }

  function lockPointAt(pt,src='pin'){
    if(!depthActive||!pt||!depthMeta)return
    const m=sampleDepthAt(pt.nx,pt.ny)
    if(m.valid&&m.x_mm!=null&&m.y_mm!=null){
      lastLockedTarget={camXyz:[m.x_mm,m.y_mm,m.depth_mm],pixel:[m.u,m.v],source:src}
      onTargetLock?.(lastLockedTarget)
    }else{
      notify('该点击位置无有效深度，请点击有深度的物体表面')
    }
  }

  function closeUvc(){
    seq++
    const had=!!stream
    stream?.getTracks().forEach(t=>t.stop())
    stream=video.srcObject=null
    clearCanvases()
    return had
  }

  async function stopDepth(sendStop=true){
    depthSeq++
    clearTimeout(depthLoopTimer);depthLoopTimer=null
    clearTimeout(metaTimer);metaTimer=null
    const wasActive=depthActive
    depthActive=false
    depthInfo=null;depthBuf=null;depthMeta=null;heatImg=null
    irBuf=null;irMeta=null;irImg=null
    lastColorFid=-1;lastDepthFid=-1;lastIrFid=-1;pinnedPt=null;hoverPt=null
    clearCanvases()
    if(sendStop&&wasActive&&depthApi){
      try{await depthApi('depth_stop')}catch{}
    }
    clear();status('图像仅在本机处理')
  }

  async function openUvc(deviceId){
    closeUvc()
    if(depthActive)await stopDepth(true)
    clear()
    clearCanvases()
    const n=seq
    try{
      status('正在请求 USB 摄像头权限…')
      const next=await navigator.mediaDevices.getUserMedia({
        video:{deviceId:deviceId?{exact:deviceId}:undefined,width:{ideal:1280}},
        audio:false,
      })
      if(n!==seq){next.getTracks().forEach(t=>t.stop());return}
      stream=video.srcObject=next
      const track=stream.getVideoTracks()[0]
      track.onended=()=>{if(stream===next){closeUvc();clear();status('摄像头已断开')}}
      await video.play()
      if(n!==seq)return
      status(video.videoWidth+' × '+video.videoHeight+' · USB 彩色预览')
      log('已开启 USB 摄像头')
    }catch(e){
      if(n!==seq)return
      closeUvc();clear()
      const msg=e.name==='NotAllowedError'?'请允许浏览器和 Windows 访问相机':'摄像头不可用，请检查连接或占用'
      status(msg);notify(msg);log(msg)
    }
  }

  async function refreshUvcList(){
    try{
      const devices=await navigator.mediaDevices.enumerateDevices()
      return devices.filter(d=>d.kind==='videoinput')
    }catch{
      return []
    }
  }

  async function refreshSources(){
    const prev=sourceSel.value
    const [camDiag,uvcCams]=await Promise.all([
      depthApi?depthApi('depth_status',{scan:true}).catch(()=>null):Promise.resolve(null),
      refreshUvcList(),
    ])
    const obDevs=camDiag?.devices||[]
    const hasObDevice=obDevs.length>0
    const opts=[]

    if(hasObDevice){
      const name=obDevs[0].name||'Orbbec 深度相机'
      const suffix=obDevs.length>1?` (${obDevs.length}台)`:''
      opts.push({value:'orbbec',label:`${name}${suffix} · 深度/红外/RGB`})
    }else if(camDiag?.available!==false){
      opts.push({value:'orbbec',label:'奥比中光深度相机 (OrbbecSDK)'})
    }

    for(let i=0;i<uvcCams.length;i++){
      const d=uvcCams[i]
      if(hasObDevice&&isOrbbecUvcLabel(d.label))continue
      opts.push({
        value:'uvc:'+(d.deviceId||''),
        label:(d.label||`USB 摄像头 ${i+1}`)+' · 仅 RGB',
      })
    }

    if(!opts.length){
      opts.push({value:'orbbec',label:'未检测到相机'})
    }

    sourceSel.replaceChildren(...opts.map(o=>new Option(o.label,o.value)))
    if(prev&&opts.some(o=>o.value===prev)){
      sourceSel.value=prev
    }else if(hasObDevice){
      sourceSel.value='orbbec'
    }else{
      sourceSel.value=opts[0].value
    }
    syncLayout()
    return {camDiag,uvcCams}
  }

  function renderHeatmap(){
    if(!depthBuf||!depthMeta)return
    const {w,h,scale}=depthMeta
    if(!heatImg||heat.width!==w||heat.height!==h){
      heat.width=w;heat.height=h
      heatImg=hctx.createImageData(w,h)
    }
    const maxMm=Math.max(500,+$('depthRange').value||3000)
    const px=heatImg.data
    const invSpan=255/(maxMm-DEPTH_MIN_MM)
    for(let i=0;i<w*h;i++){
      const rv=depthBuf[i]
      const p=i*4
      if(!rv){
        px[p]=18;px[p+1]=26;px[p+2]=32;px[p+3]=255
        continue
      }
      const mm=rv*scale
      if(mm<50||mm>10000){
        px[p]=18;px[p+1]=26;px[p+2]=32;px[p+3]=255
        continue
      }
      let idx=Math.round((mm-DEPTH_MIN_MM)*invSpan)
      if(idx<0)idx=0
      else if(idx>255)idx=255
      const l=idx*3
      px[p]=DEPTH_LUT[l];px[p+1]=DEPTH_LUT[l+1];px[p+2]=DEPTH_LUT[l+2];px[p+3]=255
    }
    hctx.putImageData(heatImg,0,0)
  }

  function renderIr(){
    if(!irBuf||!irMeta)return
    const {w,h,bitDepth}=irMeta
    if(!irImg||irOff.width!==w||irOff.height!==h){
      irOff.width=w;irOff.height=h
      irImg=irOctx.createImageData(w,h)
    }
    const px=irImg.data
    const n=w*h
    const autoGain=$('irAutoGain').checked
    let scale=255/((1<<Math.min(16,Math.max(8,bitDepth||10)))-1)
    let lo=0
    if(autoGain){
      let hi=0,step=Math.max(1,Math.floor(n/2000))
      const samples=[]
      for(let i=0;i<n;i+=step)samples.push(irBuf[i])
      samples.sort((a,b)=>a-b)
      lo=samples[Math.floor(samples.length*0.02)]||0
      hi=samples[Math.floor(samples.length*0.985)]||1
      scale=255/Math.max(1,hi-lo)
    }
    for(let i=0;i<n;i++){
      let v=Math.round((irBuf[i]-lo)*scale)
      if(v<0)v=0;else if(v>255)v=255
      const p=i*4
      px[p]=v;px[p+1]=v;px[p+2]=v;px[p+3]=255
    }
    irOctx.putImageData(irImg,0,0)
  }

  function drawCrosshair(targetCtx,w,h,pt,color='#60cdff'){
    const x=pt.nx*(w-1),y=pt.ny*(h-1)
    const r=Math.max(5,Math.round(w/85))
    targetCtx.save()
    targetCtx.strokeStyle='rgba(0,0,0,0.75)';targetCtx.lineWidth=3.2
    targetCtx.beginPath();targetCtx.moveTo(x-r*1.9,y);targetCtx.lineTo(x+r*1.9,y);targetCtx.moveTo(x,y-r*1.9);targetCtx.lineTo(x,y+r*1.9);targetCtx.stroke()
    targetCtx.strokeStyle=color;targetCtx.lineWidth=1.6
    targetCtx.beginPath();targetCtx.moveTo(x-r*1.9,y);targetCtx.lineTo(x+r*1.9,y);targetCtx.moveTo(x,y-r*1.9);targetCtx.lineTo(x,y+r*1.9);targetCtx.stroke()
    targetCtx.restore()
  }

  function draw(){
    if(stream){
      if(video.readyState<2)return
      if(raw.width!==video.videoWidth||raw.height!==video.videoHeight){
        raw.width=video.videoWidth;raw.height=video.videoHeight
      }
      source.drawImage(video,0,0)
    }else if(!depthActive)return

    const sel=getSelectedStreams()
    const isOverlay=depthActive&&(currentLayout==='overlay'||currentLayout==='tri-overlay')

    if(depthActive&&sel.depth&&depthBuf&&depthMeta){
      renderHeatmap()
      if(depthCanvas.width!==depthMeta.w||depthCanvas.height!==depthMeta.h){
        depthCanvas.width=depthMeta.w;depthCanvas.height=depthMeta.h
      }
      dctx.drawImage(heat,0,0)
      if(pinnedPt)drawCrosshair(dctx,depthCanvas.width,depthCanvas.height,pinnedPt,'#60cdff')
      mirrorCanvas(depthCanvas,miniDepth)
    }
    if(depthActive&&sel.ir&&irBuf&&irMeta){
      renderIr()
      if(irCanvas.width!==irMeta.w||irCanvas.height!==irMeta.h){
        irCanvas.width=irMeta.w;irCanvas.height=irMeta.h
      }
      ictx.drawImage(irOff,0,0)
      if(pinnedPt)drawCrosshair(ictx,irCanvas.width,irCanvas.height,pinnedPt,'#ffd666')
      mirrorCanvas(irCanvas,miniIr)
    }

    if(sel.rgb&&(hasDepthColor||stream)){
      const {width:w,height:h}=raw
      if(w&&h){
        if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h}
        ctx.drawImage(raw,0,0)
        if(isOverlay&&sel.depth&&depthBuf&&depthMeta){
          ctx.save();ctx.globalAlpha=0.45;ctx.drawImage(heat,0,0,w,h);ctx.restore()
        }
        if(rgb){
          const k=w/240
          small.width=240;small.height=Math.round(h/k)
          sample.drawImage(raw,0,0,240,small.height)
          const obj=detect(sample.getImageData(0,0,240,small.height).data,240,small.height,rgb,+$('tolerance').value)
          result=null
          if(obj){
            for(const key in obj)obj[key]=Math.round(obj[key]*k)
            const {x,y,left,top,width,height}=obj
            ctx.strokeStyle='#00335f';ctx.lineWidth=k*2.2
            ctx.strokeRect(left,top,width,height)
            ctx.strokeStyle='#60cdff';ctx.lineWidth=k*1.1
            ctx.strokeRect(left,top,width,height)
            ctx.beginPath();ctx.arc(x,y,k*3,0,Math.PI*2);ctx.fillStyle='#fff';ctx.fill();ctx.stroke()

            let depthInfoObj=null
            if(depthActive&&depthBuf&&depthMeta){
              const dm=sampleDepthAt(x/Math.max(1,w-1),y/Math.max(1,h-1))
              if(dm.valid){
                depthInfoObj=dm
                const tag='Z '+dm.depth_mm.toFixed(0)+'mm'
                ctx.save()
                ctx.font='600 '+Math.max(12,Math.round(k*5.5))+'px "Segoe UI",Consolas,sans-serif'
                const tw=ctx.measureText(tag).width+10
                const tx=Math.max(4,Math.min(w-tw-4,left)),ty=Math.max(18,top-6)
                ctx.fillStyle='rgba(0,38,71,0.86)';ctx.fillRect(tx,ty-Math.round(k*6.5),tw,Math.round(k*7.8))
                ctx.fillStyle='#60cdff';ctx.fillText(tag,tx+5,ty-2)
                ctx.restore()
              }
            }
            result={
              source:depthActive?'dabai-rgbd':'camera',
              imageSize:[w,h],unit:'pixel',origin:'top-left',target:obj,rgb,
            }
            if(depthActive&&depthMeta){
              result.align_mode=depthInfo?.align||'off'
              result.intrinsics={fx:depthMeta.fx,fy:depthMeta.fy,cx:depthMeta.cx,cy:depthMeta.cy,width:depthMeta.intrW,height:depthMeta.intrH}
              if(depthInfoObj){
                result.depth_mm=depthInfoObj.depth_mm
                if(depthInfoObj.x_mm!=null&&depthInfoObj.y_mm!=null){
                  result.xyz_mm=[depthInfoObj.x_mm,depthInfoObj.y_mm,depthInfoObj.depth_mm]
                }
                result.coord_frame='camera_optical'
              }
            }
          }
          $('save').disabled=!result
          const lb=$('lockBlobBtn');if(lb)lb.disabled=!(depthActive&&result?.xyz_mm)
          if(result){
            let txt='像素 X '+obj.x+' · Y '+obj.y+' ('+w+'×'+h+')'
            if(result.depth_mm!=null){
              txt+='\n深度 Z '+result.depth_mm.toFixed(1)+' mm'
              if(result.xyz_mm)txt+='\n3D ('+result.xyz_mm.map(v=>v.toFixed(1)).join(', ')+') mm'
            }
            $('result').textContent=txt
          }else{
            $('result').textContent='未找到目标，请调整容差'
          }
        }
        if(depthActive&&pinnedPt)drawCrosshair(ctx,w,h,pinnedPt,'#60cdff')
        mirrorCanvas(canvas,miniRgb)
      }
    }
    if(depthActive)updateDepthCard(pinnedPt||hoverPt||{nx:0.5,ny:0.5})
  }

  async function fetchDepthTick(token){
    if(!depthActive||token!==depthSeq)return
    const visionVisible=!$('tab-vision')?.hidden
    const homeVisible=!$('tab-home')?.hidden
    if(document.hidden||(!visionVisible&&!homeVisible)){
      depthLoopTimer=setTimeout(()=>fetchDepthTick(token),250)
      return
    }
    const sel=getSelectedStreams()
    const headers={'X-Session':session||''}
    const wantC=sel.rgb&&depthInfo?.color_active!==false
    const wantD=sel.depth&&depthInfo?.depth_active!==false
    const wantI=sel.ir&&depthInfo?.ir_active!==false
    try{
      const mkOpts=()=>({headers,cache:'no-store',signal:AbortSignal.timeout(4000)})
      const cUrl=lastColorFid>=0?`/depth/color?since=${lastColorFid}`:'/depth/color'
      const dUrl=lastDepthFid>=0?`/depth/map?since=${lastDepthFid}`:'/depth/map'
      const iUrl=lastIrFid>=0?`/depth/ir?since=${lastIrFid}`:'/depth/ir'
      const [cRes,dRes,iRes]=await Promise.all([
        wantC?fetch(cUrl,mkOpts()):Promise.resolve(null),
        wantD?fetch(dUrl,mkOpts()):Promise.resolve(null),
        wantI?fetch(iUrl,mkOpts()):Promise.resolve(null),
      ])
      if(token!==depthSeq)return
      if(cRes&&cRes.status===200){
        const fid=+(cRes.headers.get('X-Frame-Id')||0)
        if(fid!==lastColorFid){
          const blob=await cRes.blob()
          if(token!==depthSeq)return
          const url=URL.createObjectURL(blob)
          await new Promise(resolve=>{
            const img=new Image()
            img.onload=()=>{
              if(token===depthSeq){
                if(raw.width!==img.naturalWidth||raw.height!==img.naturalHeight){
                  raw.width=img.naturalWidth;raw.height=img.naturalHeight
                }
                source.drawImage(img,0,0)
                hasDepthColor=true;lastColorFid=fid
              }
              URL.revokeObjectURL(url);resolve()
            }
            img.onerror=()=>{URL.revokeObjectURL(url);resolve()}
            img.src=url
          })
        }
      }
      if(dRes&&dRes.status===200){
        const fid=+(dRes.headers.get('X-Frame-Id')||0)
        if(fid!==lastDepthFid){
          const w=+(dRes.headers.get('X-Width')||0)
          const h=+(dRes.headers.get('X-Height')||0)
          const ab=await dRes.arrayBuffer()
          if(token!==depthSeq)return
          if(w>0&&h>0&&ab.byteLength>=w*h*2){
            depthBuf=new Uint16Array(ab,0,w*h)
            depthMeta={
              w,h,
              scale:+(dRes.headers.get('X-Depth-Scale')||1)||1,
              aligned:dRes.headers.get('X-Aligned')==='1',
              fx:+(dRes.headers.get('X-Fx')||0)||0,
              fy:+(dRes.headers.get('X-Fy')||0)||0,
              cx:+(dRes.headers.get('X-Cx')||0)||0,
              cy:+(dRes.headers.get('X-Cy')||0)||0,
              intrW:+(dRes.headers.get('X-Intr-W')||w)||w,
              intrH:+(dRes.headers.get('X-Intr-H')||h)||h,
              fid,
            }
            lastDepthFid=fid
          }
        }
      }
      if(iRes&&iRes.status===200){
        const fid=+(iRes.headers.get('X-Frame-Id')||0)
        if(fid!==lastIrFid){
          const w=+(iRes.headers.get('X-Width')||0)
          const h=+(iRes.headers.get('X-Height')||0)
          const bits=+(iRes.headers.get('X-Bit-Depth')||10)||10
          const fmt=iRes.headers.get('X-Format')||'Y10'
          const ab=await iRes.arrayBuffer()
          if(token!==depthSeq)return
          if(w>0&&h>0){
            if(ab.byteLength>=w*h*2){
              irBuf=new Uint16Array(ab,0,w*h)
              irMeta={w,h,bitDepth:bits,fmt,fid};hasIr=true;lastIrFid=fid
            }else if(ab.byteLength>=w*h){
              irBuf=new Uint8Array(ab,0,w*h)
              irMeta={w,h,bitDepth:8,fmt,fid};hasIr=true;lastIrFid=fid
            }
          }
        }
      }
      if(token===depthSeq){
        syncLayout()
        try{
          draw()
        }catch(err){
          console.error('vision draw error:',err)
        }
        const isOv=currentLayout==='overlay'||currentLayout==='tri-overlay'
        const aTxt=sel.rgb&&sel.depth?(depthInfo?.align==='hw'?' · D2C 硬件':depthInfo?.align==='sw'?' · D2C 软件':' · 未对齐'):''
        if(rgbTag){
          const rSize=hasDepthColor?` · ${raw.width}×${raw.height}`:' · 等待中'
          rgbTag.textContent=(isOv?'RGB + Depth 叠加':'RGB 彩色')+rSize+(isOv?aTxt:'')
        }
        if(depthTag){
          const dSize=depthMeta?` · ${depthMeta.w}×${depthMeta.h}`:' · 等待中'
          depthTag.textContent='Depth 深度'+dSize+aTxt
        }
        if(irTag){
          const iSize=irMeta?` · ${irMeta.w}×${irMeta.h}`+(irMeta.bitDepth?` (${irMeta.bitDepth}bit)`:''):' · 无信号'
          irTag.textContent='IR 红外'+iSize
        }
        const parts=[]
        if(sel.rgb)parts.push('RGB '+(hasDepthColor?`${raw.width}×${raw.height}`:'等待中'))
        if(sel.depth)parts.push('深度 '+(depthMeta?`${depthMeta.w}×${depthMeta.h}`:'等待'))
        if(sel.ir)parts.push('红外 '+(irMeta?`${irMeta.w}×${irMeta.h}`+(irMeta.bitDepth?`(${irMeta.bitDepth}bit)`:''):'无'))
        const ciEl=$('camInfo');if(ciEl)ciEl.textContent=parts.join(' · ')+aTxt
        const mcEl=$('miniCamInfo');if(mcEl)mcEl.textContent=parts.join(' · ')
      }
    }catch(err){
      if(err?.name!=='AbortError'&&err?.name!=='TimeoutError'){
        console.warn('depth poll error:',err)
      }
    }
    if(token===depthSeq&&depthActive){
      depthLoopTimer=setTimeout(()=>fetchDepthTick(token),75)
    }
  }

  async function startOrbbec(){
    if(depthBusy||!depthApi)return
    const sel=getSelectedStreams()
    if(!sel.rgb&&!sel.depth&&!sel.ir){
      notify('请至少选择一个图像流（RGB / 深度 / 红外）')
      return
    }
    depthBusy=true
    $('openCam').disabled=true;$('miniOpenCam').disabled=true
    syncCapabilityControls()
    try{
      const hadUvc=closeUvc()
      clear()
      clearCanvases()
      if(hadUvc){
        status('正在释放 USB 摄像头句柄…')
        await new Promise(r=>setTimeout(r,350))
      }
      const align=$('alignMode').value
      const names=[]
      if(sel.rgb)names.push('RGB')
      if(sel.depth)names.push('深度')
      if(sel.ir)names.push('红外')
      status(`正在打开相机（${names.join(' + ')}）…`)
      const st=await depthApi('depth_start',{
        align,
        enable_color:sel.rgb,
        enable_depth:sel.depth,
        enable_ir:sel.ir,
      })
      depthInfo=st;depthActive=true;depthStartedAt=performance.now()
      lastColorFid=-1;lastDepthFid=-1;lastIrFid=-1
      const token=++depthSeq
      syncLayout()
      const devName=st.device?.name||'DaBai DC1'
      const activeNames=[]
      if(st.color_active!==false&&sel.rgb)activeNames.push('RGB')
      if(st.depth_active!==false&&sel.depth)activeNames.push('深度')
      if(st.ir_active&&sel.ir)activeNames.push('红外')
      const alignNote=(sel.rgb&&sel.depth)?` · ${st.align==='hw'?'D2C 硬件':st.align==='sw'?'D2C 软件':'原始'}对齐`:''
      const msg=`已开启 ${devName}（${activeNames.join(' + ')||names.join(' + ')}${alignNote}）`
      log(msg);notify(msg)
      fetchDepthTick(token)
      const metaPoll=async()=>{
        if(!depthActive||token!==depthSeq)return
        try{
          const next=await depthApi('depth_status',{scan:false})
          if(!depthActive||token!==depthSeq)return
          if(next&&next.running===false){
            const errMsg=next.error||'深度相机流已停止，请检查 USB 连接后重新开启'
            log(errMsg);notify(errMsg)
            await stopDepth(false)
            return
          }
          if(next)depthInfo=next
        }catch{}
        if(depthActive&&token===depthSeq)metaTimer=setTimeout(metaPoll,1200)
      }
      metaTimer=setTimeout(metaPoll,1200)
    }catch(e){
      depthActive=false;depthInfo=null
      const msg=e.message||'未能打开深度相机，请检查 USB 连接和驱动'
      status(msg);notify(msg);log(msg)
    }finally{
      depthBusy=false
      $('openCam').disabled=false;$('miniOpenCam').disabled=false
      syncLayout()
    }
  }

  async function restartOrbbec(){
    if(depthBusy)return
    await stopDepth(true)
    await startOrbbec()
  }

  async function toggleCamera(){
    if(depthActive){
      await stopDepth(true)
      log('已关闭深度相机')
      return
    }
    if(stream){
      closeUvc()
      clear()
      status('图像仅在本机处理')
      log('已关闭 USB 摄像头')
      return
    }
    const val=sourceSel.value||'orbbec'
    if(val.startsWith('uvc:')){
      await openUvc(val.slice(4))
    }else{
      await startOrbbec()
    }
  }

  function onStreamToggle(e){
    if(!isOrbbecSource()){
      e.target.checked=e.target===chkRgb
      return
    }
    if(!chkRgb.checked&&!chkDepth.checked&&!chkIr.checked){
      e.target.checked=true
      notify('请至少保留一个图像流')
      return
    }
    orbbecSel={rgb:!!chkRgb.checked,depth:!!chkDepth.checked,ir:!!chkIr.checked}
    syncLayout()
    draw()
    if(depthActive){
      const needRestart=(orbbecSel.rgb&&depthInfo?.color_active===false)
        ||(orbbecSel.depth&&depthInfo?.depth_active===false)
        ||(orbbecSel.ir&&depthInfo?.ir_active===false)
      if(needRestart){
        restartOrbbec()
      }
    }
  }

  function downloadCanvas(c,name){
    const a=document.createElement('a')
    a.download=name+'-'+Date.now()+'.png'
    a.href=c.toDataURL('image/png')
    a.click()
  }

  $('openCam').onclick=toggleCamera
  $('miniOpenCam').onclick=toggleCamera
  chkRgb.onchange=onStreamToggle
  chkDepth.onchange=onStreamToggle
  chkIr.onchange=onStreamToggle
  sourceSel.onchange=async()=>{
    const wasRunning=depthActive||!!stream
    const nextIsOb=isOrbbecSource()
    if(nextIsOb){
      chkRgb.checked=orbbecSel.rgb
      chkDepth.checked=orbbecSel.depth
      chkIr.checked=orbbecSel.ir
    }
    syncLayout()
    if(wasRunning){
      if(depthActive)await stopDepth(true)
      if(stream)closeUvc()
      await toggleCamera()
    }
  }
  $('alignMode').onchange=()=>{
    const sel=getSelectedStreams()
    if(depthActive&&sel.rgb&&sel.depth)restartOrbbec()
  }
  $('depthRange').onchange=()=>{syncLayout();draw()}
  $('irAutoGain').onchange=()=>draw()

  canvas.onclick=e=>{
    if(!hasDepthColor&&!stream)return
    const pt=canvasNormCoords(canvas,e)
    if(!pt||!raw.width||!raw.height)return
    const sx=Math.max(0,Math.min(raw.width-1,Math.floor(pt.nx*raw.width)))
    const sy=Math.max(0,Math.min(raw.height-1,Math.floor(pt.ny*raw.height)))
    rgb=[...source.getImageData(sx,sy,1,1).data].slice(0,3)
    $('sample').textContent='RGB '+rgb.join(' / ')
    $('sample').style.borderLeft='14px solid rgb('+rgb.join(',')+')'
    if(depthActive){
      pinnedPt=pt
      lockPointAt(pt,'pin')
    }
    draw()
  }
  depthCanvas.onclick=e=>{
    const pt=canvasNormCoords(depthCanvas,e)
    if(!pt)return
    pinnedPt=pt;updateDepthCard(pt);lockPointAt(pt,'pin');draw()
  }
  irCanvas.onclick=e=>{
    const pt=canvasNormCoords(irCanvas,e)
    if(!pt)return
    pinnedPt=pt;updateDepthCard(pt);lockPointAt(pt,'pin');draw()
  }
  const onHover=el=>e=>{
    if(!depthActive)return
    const pt=canvasNormCoords(el,e)
    if(!pt)return
    hoverPt=pt
    if(!pinnedPt)updateDepthCard(pt)
  }
  canvas.onmousemove=onHover(canvas)
  depthCanvas.onmousemove=onHover(depthCanvas)
  irCanvas.onmousemove=onHover(irCanvas)

  $('clear').onclick=()=>{clear();draw()}
  $('tolerance').oninput=e=>{$('tolOut').value=e.target.value;draw()}
  $('save').onclick=()=>{if(result){save('PiPER-Target-3D',result);log('已导出 3D 定位结果 JSON')}}
  const lockBlobBtn=$('lockBlobBtn')
  if(lockBlobBtn){
    lockBlobBtn.onclick=()=>{
      if(!depthActive||!result?.xyz_mm||!result?.target){
        notify('请先开启深度相机并在 RGB 画面中框出有效色块')
        return
      }
      const w=result.imageSize?.[0]||raw.width||1
      const h=result.imageSize?.[1]||raw.height||1
      pinnedPt={nx:result.target.x/Math.max(1,w-1),ny:result.target.y/Math.max(1,h-1)}
      lastLockedTarget={
        camXyz:result.xyz_mm.slice(0,3),
        pixel:[result.target.x,result.target.y],
        source:'blob',
      }
      onTargetLock?.(lastLockedTarget)
      draw()
      notify(`已锁定色块中心 (${lastLockedTarget.camXyz.map(v=>v.toFixed(0)).join(', ')}) mm`)
      log('已将色块连通域中心锁定为静止抓取目标')
    }
  }
  $('shot').onclick=()=>{
    const sel=getSelectedStreams()
    const isOverlay=depthActive&&(currentLayout==='overlay'||currentLayout==='tri-overlay')
    const saved=[]
    if(sel.rgb&&((stream&&video.readyState>=2)||(depthActive&&hasDepthColor))){
      downloadCanvas(isOverlay?canvas:raw,isOverlay?'PiPER-RGBD-Overlay':'PiPER-RGB')
      saved.push(isOverlay?'叠加图':'RGB')
    }
    if(depthActive&&sel.depth&&!isOverlay&&depthMeta){
      downloadCanvas(heat,'PiPER-Depth')
      saved.push('深度')
    }
    if(depthActive&&sel.ir&&hasIr){
      downloadCanvas(irOff,'PiPER-IR')
      saved.push('红外')
    }
    if(saved.length)log('已保存截图：'+saved.join(' / '))
  }

  window.addEventListener('pagehide',()=>{closeUvc()})
  setInterval(()=>{if(stream&&!document.hidden)draw()},80)
  syncLayout()
  refreshSources()
  function buildPointCloud({stride=3,maxMm=2500,camToBaseFn=null}={}){
    if(!depthActive||!depthBuf||!depthMeta||!depthMeta.w||!depthMeta.h){
      return {count:0,error:'请先开启深度相机并等待收到深度帧'}
    }
    const {w,h,scale,fx,fy,cx,cy,intrW,intrH}=depthMeta
    if(!(fx>0&&fy>0)){
      return {count:0,error:'尚未获取到有效的相机内参'}
    }
    let efx=fx,efy=fy,ecx=cx,ecy=cy
    if(intrW>0&&intrH>0&&(intrW!==w||intrH!==h)){
      const sx=w/intrW,sy=h/intrH
      efx*=sx;ecx*=sx;efy*=sy;ecy*=sy
    }
    let rgbData=null,rw=0,rh=0
    if(hasDepthColor&&raw.width>0&&raw.height>0){
      rw=raw.width;rh=raw.height
      rgbData=source.getImageData(0,0,rw,rh).data
    }
    const st=Math.max(1,Math.min(10,Math.round(stride)))
    const posList=[]
    const linList=[]
    const srgbList=[]
    const invSpan=255/(Math.max(500,maxMm)-DEPTH_MIN_MM)
    const invFx=1/efx,invFy=1/efy
    const srgbLin=buildPointCloud._lut||(buildPointCloud._lut=(()=>{
      const a=new Float32Array(256)
      for(let i=0;i<256;i++){const c=i/255;a[i]=c<=0.04045?c/12.92:Math.pow((c+0.055)/1.055,2.4)}
      return a
    })())
    for(let v=0;v<h;v+=st){
      const row=v*w
      const yFac=(v-ecy)*invFy
      for(let u=0;u<w;u+=st){
        const rv=depthBuf[row+u]
        if(!rv)continue
        const zMm=rv*scale
        if(zMm<50||zMm>maxMm)continue
        const xMm=(u-ecx)*invFx*zMm
        const yMm=yFac*zMm
        const ptMm=camToBaseFn?camToBaseFn([xMm,yMm,zMm]):[xMm,yMm,zMm]
        if(!ptMm)continue
        posList.push(ptMm[0]/1000,ptMm[1]/1000,ptMm[2]/1000)
        let r=120,g=180,b=255
        if(rgbData){
          const ru=Math.min(rw-1,Math.round(u*(rw-1)/Math.max(1,w-1)))
          const rv2=Math.min(rh-1,Math.round(v*(rh-1)/Math.max(1,h-1)))
          const p=(rv2*rw+ru)*4
          r=rgbData[p];g=rgbData[p+1];b=rgbData[p+2]
        }else{
          let idx=Math.round((zMm-DEPTH_MIN_MM)*invSpan)
          if(idx<0)idx=0;else if(idx>255)idx=255
          const l=idx*3
          r=DEPTH_LUT[l];g=DEPTH_LUT[l+1];b=DEPTH_LUT[l+2]
        }
        linList.push(srgbLin[r],srgbLin[g],srgbLin[b])
        srgbList.push(r,g,b)
      }
    }
    const count=posList.length/3
    return {
      count,
      positions:new Float32Array(posList),
      colors:new Float32Array(linList),
      srgb:new Uint8Array(srgbList),
      frame:camToBaseFn?'base':'camera',
    }
  }

  function exportColoredPly({stride=2,maxMm=2500,camToBaseFn=null}={}){
    const pc=buildPointCloud({stride,maxMm,camToBaseFn})
    if(!pc.count){
      return {ok:false,error:pc.error||'当前视距内无有效深度点'}
    }
    const lines=[
      'ply',
      'format ascii 1.0',
      'element vertex '+pc.count,
      'property float x',
      'property float y',
      'property float z',
      'property uchar red',
      'property uchar green',
      'property uchar blue',
      'end_header',
    ]
    const p=pc.positions,c=pc.srgb
    for(let i=0;i<pc.count;i++){
      const o=i*3
      lines.push(`${p[o].toFixed(4)} ${p[o+1].toFixed(4)} ${p[o+2].toFixed(4)} ${c[o]} ${c[o+1]} ${c[o+2]}`)
    }
    const blob=new Blob([lines.join('\n')+'\n'],{type:'text/plain;charset=utf-8'})
    const filename=`PiPER-Cloud-${pc.frame}-${Date.now()}.ply`
    const a=document.createElement('a')
    a.href=URL.createObjectURL(blob)
    a.download=filename
    a.click()
    setTimeout(()=>URL.revokeObjectURL(a.href),5000)
    return {ok:true,count:pc.count,filename}
  }

  return {
    isDepthRunning:()=>depthActive,
    getDepthInfo:()=>depthInfo,
    getDepthFrameId:()=>depthMeta?.fid??-1,
    getLockedTarget:()=>lastLockedTarget,
    buildPointCloud,
    exportColoredPly,
    refreshUvcList,
    refreshSources,
  }
}
