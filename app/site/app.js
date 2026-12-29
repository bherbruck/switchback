import {initRenderer} from '../render.mjs';
const $=s=>document.querySelector(s), id=s=>document.getElementById(s)
const icon=name=>'<svg aria-hidden="true" class="icon"><use href="#icon-'+name+'"/></svg>'
document.querySelectorAll('[data-i]').forEach(el=>el.outerHTML=icon(el.dataset.i))
const names=['Ripples','Cross slope','Flat','Random hills','Step rails','Slalom']
function terrain(i){
 const point=(x,y,h=0)=>[60+(x-y)*24,33+(x+y)*10-h].map(z=>z.toFixed(2)).join(',')
 const poly=(v,o)=>'<polygon points="'+v.join(' ')+'" fill="currentColor" fill-opacity="'+o+'" stroke-width=".8"/>'
 const height=(x,y)=>[4.6*Math.sin(6.7*x+1.4*y),11*x+5,0,6*Math.sin(4*x+3*y)*Math.cos(4*y)+4*Math.sin(6*y-3*x)+3,0,0][i]
 let s='<svg viewBox="0 0 120 62" stroke="currentColor" stroke-linejoin="round" fill="none" aria-hidden="true">'
 let p=(x,y)=>point(x,y,height(x,y))
 let at=(x,y)=>p(x/8-1,y/8-1)
 for (let j=0;j<16;j++){
  for(let k=0;k<2;k++){
   let a=k?at(j,16):at(16,j),b=k?at(j+1,16):at(16,j+1)
   s+=poly([a,b,k?point((j+1)/8-1,1,-4):point(1,(j+1)/8-1,-4),k?point(j/8-1,1,-4):point(1,j/8-1,-4)],k?.13:.31)
  }
 }
 for(let j=0;j<=16;j+=2){
  for(let k=0;k<2;k++){
   let pts=Array.from({length:17},(_,z)=>k?at(j,z):at(z,j))
   s+='<polyline points="'+pts.join(' ')+'" stroke-width="'+(j===0||j===16?1.25:.75)+'" opacity="'+(j===0||j===16?1:.72)+'"/>'
  }
 }
 function block(x,y,w,d,h){
  const v=z=>[[x,y],[x+w,y],[x+w,y+d],[x,y+d]].map(a=>point(...a,z)),a=v(0),b=v(h)
  s+=poly([a[1],a[2],b[2],b[1]],.68)+poly([a[2],a[3],b[3],b[2]],.4)+poly(b,.95)
 }
 if(i===4)for(let x of [-.73,-.24,.25,.74])block(x,-.84,.075,1.68,6)
 if(i===5)for(let [x,y] of [[-.78,-.32],[-.15,.27],[.42,-.52]])block(x,y,.24,.32,18)
 return s+'</svg>'
}
for(let i of [2,0,1,3,4,5])id('courses').insertAdjacentHTML('beforeend','<button class="course" data-scene="'+i+'" aria-pressed="'+(i===2)+'" title="'+names[i]+' ('+(i+1)+')">'+terrain(i)+names[i]+'</button>')
const keyNames=['Q','W','E','A','S','D'], hints=['Turn left','Forward','Turn right','Strafe left','Reverse','Strafe right']
keyNames.forEach((k,i)=>id('drive').insertAdjacentHTML('beforeend','<button data-key="'+k+'" title="'+hints[i]+'" aria-label="'+hints[i]+'">'+icon(['undo-2','arrow-up','redo-2','arrow-left','arrow-down','arrow-right'][i])+k+'</button>'))
const feet=['FL','FR','RL','RR']
for(let f of feet)id('feet').insertAdjacentHTML('beforeend','<div class="foot" id="'+f+'">'+f+'<span><i></i></span></div>')
for(let [name,keys] of [['Drive and strafe','W A S D'],['Turn','Q E'],['Lower or raise','C F'],['Precision speed','Shift'],['Stop','Space'],['Hop up or down','U'],['Play or exit demo','Enter'],['Pause or reset','P R'],['Cycle view or recenter','V Home'],['Cycle terrain or shuffle hills / rails','T N'],['Learned policy or trim','B G'],['Servo variation','M'],['Kick sideways','J'],['Self-right or cancel','X'],['Stop recovery','Esc'],['Roll test with hoops','K'],['Invert on current terrain','I']])
 id('bindings').insertAdjacentHTML('beforeend','<div>'+name+'<span class="space"></span>'+keys.split(' ').map(k=>'<kbd>'+k+'</kbd>').join('')+'</div>')
const canvas=id('scene'),chart=id('chart'),plot=chart.getContext('2d')
let state={},samples=[],lastTime=-1,msgTimer,keys=new Set(),pointers=new Map(),oldCommand=''
const put=(name,text)=>{if(id(name).textContent!==String(text))id(name).textContent=text}
function flash(t,ms=1500){clearTimeout(msgTimer);put('notice',t);msgTimer=setTimeout(()=>put('notice',''),ms)}
function resize(){
 const w=canvas.clientWidth,h=canvas.clientHeight
 if(!w||!h)return
 const scale=Math.min(2,Math.max(1.25,devicePixelRatio),Math.sqrt(2250000/(w*h)))
 canvas.width=Math.round(w*scale);canvas.height=Math.round(h*scale)
 send('aspect',w/h)
 chart.width=Math.round(chart.clientWidth*devicePixelRatio);chart.height=Math.round(chart.clientHeight*devicePixelRatio)
 plot.setTransform(devicePixelRatio,0,0,devicePixelRatio,0,0)
}
new ResizeObserver(resize).observe(canvas)
function graph(d){
 if(d.revision!==state.revision||d.t<lastTime){samples=[];lastTime=-1}
 if(d.t-lastTime>.05){lastTime=d.t;samples.push([d.t,d.speed])}
 while(samples.length&&samples[0][0]<d.t-6.2)samples.shift()
 const w=chart.clientWidth-26,h=chart.clientHeight-3
 if(w<1||h<1)return
 plot.clearRect(0,0,w+26,h+4)
 plot.lineWidth=1;plot.strokeStyle='#323943'
 plot.beginPath()
 for(let i=0;i<=4;i++){let y=Math.round(i*h/4)+.5;plot.moveTo(0,y);plot.lineTo(w,y)}
 for(let i=0;i<=8;i++){let x=Math.round(i*w/8)+.5;plot.moveTo(x,.5);plot.lineTo(x,h)}
 plot.stroke()
 const path=new Path2D();path.moveTo(0,h)
 let y=h
 for(const [t,v] of samples){y=h*(1-Math.min(1,v/250));path.lineTo(Math.max(0,w-(d.t-t)*w/6),y)}
 path.lineTo(w,y);plot.strokeStyle='#66bcff';plot.lineWidth=2;plot.stroke(path)
 path.lineTo(w,h);path.closePath();let g=plot.createLinearGradient(0,0,0,h)
 g.addColorStop(0,'#459cff72');g.addColorStop(1,'#459cff06');plot.fillStyle=g;plot.fill(path)
 plot.fillStyle='#83caff';plot.beginPath();plot.arc(w,y,2.9,0,2*Math.PI);plot.fill()
}
function setIcon(el,ic,label,show=false){
 el.innerHTML=icon(ic)+(show?'<span>'+label+'</span>':'')
 el.setAttribute('aria-label',label);el.title=label
}
const servoProfile=id('servoProfile')
function showServos(m){
 const active=!!m
 const visible=!servoProfile.hidden
 if(visible!==active){
  servoProfile.hidden=!active
  id('servoSwitch').setAttribute('aria-checked',String(active))
  if(!active){
   servoProfile.open=false
   for(const k of ['sampleId','supplyRest','meanPlay','period','latency','supply','torque','rms'])put(k,'')
  }
 }
 if(!m)return
 const fmt=(value,unit,n=2)=>Number.isFinite(value)?value.toFixed(n)+unit:'—'
 put('sampleId','#'+m.seed)
 put('supplyRest',fmt(m.voltage,' V'))
 put('meanPlay',fmt(m.gap,'°'))
 put('period',fmt(m.period,' ms',0))
 put('latency',fmt(m.latency,' ms',0))
 put('supply',fmt(m.load,' V'))
 put('torque',fmt(m.peak,' N·m'))
 put('rms',fmt(m.rms,' N·m RMS'))
 id('rms').classList.toggle('high',m.rms>.98)
}
document.addEventListener('pointerdown',e=>{
 if(servoProfile.open&&!servoProfile.contains(e.target))servoProfile.open=false
})
function display(d){
 showServos(d.motors)
 if(state.scene!==d.scene||state.seed!==d.seed){
  document.querySelectorAll('[data-scene]').forEach(b=>b.setAttribute('aria-pressed',String(+b.dataset.scene===d.scene)))
  const rail=d.scene===4
  id('shuffle').hidden=!(rail||d.scene===3)
  id('trail').hidden=d.scene!==2&&id('shuffle').hidden
  setIcon(id('shuffle'),'shuffle',rail?'New rails':'New hills',true)
  put('detail',['','12° bank','','Seed '+d.seed,d.seed===427?'5 and 6 mm':'Seed '+d.seed,'140 mm'][d.scene])
 }
 if(d.trail!==state.trail)setIcon(id('trail'),d.trail?'square':'play',d.trail?'Take over':'Biped run',true)
 if(d.rig!==state.rig)id('rig').setAttribute('aria-pressed',String(d.rig))
 if(d.want!==state.want||d.fallen!==state.fallen||d.recovering!==state.recovering){
  const button=id('hind')
  button.disabled=false
  button.classList.toggle('recover',d.fallen)
  if(d.fallen){
   setIcon(button,d.recovering?'square':'rotate-ccw',d.recovering?'Stop':'Self-right',true)
   button.title=d.recovering?'Cancel recovery (Esc, Space or X)':'Attempt to stand up in place (X)'
   button.removeAttribute('aria-pressed')
  }else{
   setIcon(button,d.want?'arrow-down':'arrow-up',d.want?'Hop down':'Hop up',true)
   button.setAttribute('aria-pressed',String(d.want))
  }
 }
 if(d.fallen!==state.fallen||d.rig!==state.rig||d.stage!==state.stage){
  document.body.classList.toggle('fallen',d.fallen)
  put('rigName',d.rig?'Experimental roll hoops':'Stock chassis')
  put('recoveryTip',d.recovering?'Tap Stop or press Esc to cancel recovery.':d.stage==='Try again'?
    (d.rig?'Try X again or press R to reset.':'Press X to try again here or R to reset.'):
    'Press X or tap Self-right to try to stand up here.')
 }
 if(d.upright!==state.upright||d.fallen!==state.fallen){
  document.body.classList.toggle('upright',d.upright)

  const label=$('.contact h3 span')
  label.textContent=d.upright||d.fallen?'Simulated':'Estimated'
  label.title=d.upright||d.fallen?'MuJoCo contact between the foot and terrain':'Estimated from simulated servo and IMU feedback'
 }
 if(d.upright)put('travel',d.travel.toFixed(2)+' m')
 if(d.demo!==state.demo)setIcon(id('demo'),d.demo?'square':'play',d.demo?'End demo':'Run demo',true)
 if(d.paused!==state.paused)setIcon(id('pause'),d.paused?'play':'pause',d.paused?'Resume':'Pause')
 if(d.cam!==state.cam)id('camera').value=d.cam
 if(d.rate!==state.rate)id('rate').value=d.rate
 if(d.edge&&!state.edge)flash('Edge reached · Reset to continue',600000)
 if(!d.edge&&state.edge)flash('')
 id('led').style.background=d.paused||d.edge?'#f5ba63':'var(--blue)'
 put('mode',d.edge?'At edge':d.paused?'Paused':d.upright||d.fallen?d.stage:d.demo?'Demo':precise||keys.has('SHIFT')?'Precision':'Manual')
 put('time',String(Math.floor(d.t/60)).padStart(2,'0')+':'+(d.t%60).toFixed(1).padStart(4,'0'))
 id('progress').style.width=d.upright?100*d.lift+'%':d.demo?100*(d.t/d.end)+'%':'0'
 put('speed',Math.round(d.speed))
 for(let k of ['heading','yaw','height','tilt'])put(k,d[k].toFixed(k==='tilt'?2:1).replace(/^-0\.0+$/,'0.0')+(k==='height'?' mm':k==='yaw'?'°/s':'°'))
 feet.forEach((f,i)=>{
  const el=id(f),bar=el.querySelector('i')
  el.title=f+' · '+Math.round(100*d.contact[i])+(d.upright||d.fallen?'% simulated contact':'% estimated contact')
  bar.style.transform='scaleX('+d.contact[i]+')';bar.style.background=d.loaded[i]?'#66bcff':'#f38e57'
 })
 for(let k of ['policy','trim'])if(state[k]!==d[k])$('[data-act='+k+']').setAttribute('aria-checked',d[k])
 let [a,b,c]=d.cmd
 document.querySelectorAll('#drive button').forEach((el,i)=>el.classList.toggle('active',[c,a,-c,b,-a,-b][i]>.01))
 graph(d);state=d
}
// Keep WebGL on the UI thread. Only input changes and live rigid transforms cross the worker boundary.
let worker,renderer,version,terrainData,lastPacket,ready=false,busy=false,dirty=true;
let az=33,el=19,dist=.965,camMode=0,ratio=1.52;
let events=[],lastDraw=0,lastRequest=0,lastDisplay=0,failed=false;
function home(scene=state.scene??2){
 [az,el,dist]=[[35,23,1.12],[76,18,1.26],[33,19,.965],[32,26,1.23],[22,20,1.4],[35,45,1.88]][scene]
 camMode=0;dirty=true
}
function camera(heading){
 const cfg=camMode===1?[heading-90,31,dist*1.13]:camMode===2?[0,84,dist*1.34]:[az,el,dist]
 cfg[2]*=Math.max(1,1.52/ratio)**.84
 return cfg
}
function send(op,x,y,...rest){
 dirty=true
 switch(op){
  case 'aspect':ratio=x;return
  case 'home':home();break
  case 'camera':camMode=x;break
  case 'view':camMode=(camMode+1)%3;break
  case 'zoom':dist=Math.max(.59,Math.min(3.2,dist*Math.exp(Math.max(-1,Math.min(1,x)))));return
  case 'orbit':
   if(camMode)[az,el]=camera(state.heading||0)
   camMode=0;az+=x;el=Math.max(5,Math.min(87,el+y));break
  default:events.push([op,x,y,...rest]);return
 }
 id('camera').value=camMode
}
function unpack(idName){
 const el=id(idName)
 const binary=atob(el.textContent.trim())
 el.remove()
 const data=new Uint8Array(binary.length)
 for(let i=0;i<binary.length;i++)data[i]=binary.charCodeAt(i)
 return data
}
function error(e){
 failed=true;showServos(null);worker?.terminate();id('splash').hidden=false
 $('#splash div').hidden=true
 $('#splash span').textContent='Unable to run the simulator. '+String(e?.message||e).split('\n')[0].slice(0,220)
 put('health','Stopped');id('connection').classList.remove('ok')
 console.error(e)
}
async function connect(){
 try{
  if(!window.WebAssembly||!window.Worker)throw Error('Please use a recent version of Chrome, Edge or Firefox.')
  const src=URL.createObjectURL(new Blob([unpack('logic')],{type:'text/javascript'}))
  worker=new Worker(src,{name:'Switchback · MuJoCo 4.2'})
  worker.onerror=e=>error(e.message||'Worker unavailable. Try opening in Chrome or Edge.')
  worker.onmessage=({data})=>{
   if(data.error)return error(data.error)
   if(data.version){
    URL.revokeObjectURL(src);version=data.version;ready=true;if(location.hash==='#hind')send('hind')
    if(location.hash==='#belly')send('bellyTest')
    if(['#hill-roll','#rail-roll'].includes(location.hash)){
      send('scene',location.hash==='#hill-roll'?3:4)
      send('bellyTest')
    }
    if(location.hash==='#roll')send('rollTest')
    if(location.hash==='#motors'||location.hash==='#stand')send('motors')
    if(location.hash==='#stand')send('trail')
    if(location.hash==='#hoops')send('rig')
    if(location.hash==='#hills'||location.hash==='#rails'){
      send('scene',location.hash==='#hills'?3:4)
      send('trail')
    }
    if(location.hash==='#slope')send('scene',1)
    return
   }
   busy=false
   if(data.terrain){
    if(terrainData?.scene!==data.terrain.scene||terrainData?.seed!==data.terrain.seed)home(data.terrain.scene)
    terrainData=data.terrain;dirty=true
   }
   lastPacket=data
  }
  const wasm=unpack('engine')
  worker.postMessage({wasm},[wasm.buffer])
  renderer=await initRenderer(canvas,unpack('robot'))
  resize()
 }catch(e){error(e)}
}
function update(now){
 if(failed)return
 try{
  if(document.hasFocus())inputs()
  if(inView&&!document.hidden&&ready&&renderer){
    const slow=lastPacket&&(lastPacket.idle||lastPacket.state.paused||lastPacket.state.edge)
    if(!busy&&(events.length||now-lastRequest>=(slow?45:6))){
     worker.postMessage({now,events});events=[];lastRequest=now;busy=true
    }
    if(lastPacket&&(dirty||!slow||now-lastDraw>230)){
     const data=lastPacket,d=data.state
     const cam=camera(d.heading);cam[2]*=(d.rig?1.15:1)*(1+.37*d.lift);if(!camMode)cam[1]=Math.max(5,cam[1]-d.lift*5)
     renderer.draw(data.matrices,cam,data.point,terrainData)
     lastDraw=now
     if(dirty||now-lastDisplay>=32||d.revision!==state.revision){
      display({...d,cam:camMode,rate:data.rate});lastDisplay=now
     }
     if(id('splash').hidden===false){
      id('splash').hidden=true;put('health','In browser')
      id('connection').classList.add('ok')
      id('connection').title='MuJoCo '+version+' · Runs locally'
     }
     dirty=false
    }
  }
 }catch(e){error(e);return}
 requestAnimationFrame(update)
}


let precise=false,padHop=false,padKick=false
id('fine').onclick=()=>{precise=!precise;inputs()}
function inputs(){
 if(!inView||document.hidden||id('shortcuts').open||!ready)return
 let held=new Set([...keys,...pointers.values()])
 const axis=(k1,k2)=>Number(held.has(k1))-Number(held.has(k2))
 let pad=null
 try{pad=Array.from(navigator.getGamepads?.()||[]).find(p=>p?.mapping==='standard')}catch{}
 const hopHeld=!!pad?.buttons[0]?.pressed
 if(hopHeld&&!padHop)action(state.fallen?'recover':'hind')
 const kickHeld=!!pad?.buttons[1]?.pressed
 if(kickHeld&&!padKick)action('push')
 padKick=kickHeld
 padHop=hopHeld
 const stick=i=>{let v=pad?.axes[i]||0;return -Math.sign(v)*Math.max(0,(Math.abs(v)-.14)/.86)}
 let fine=precise||held.has('SHIFT')
 if(id('fine').getAttribute('aria-pressed')!==String(fine))id('fine').setAttribute('aria-pressed',fine)
 let s=fine ? .22 : 1
 let v=[s*(axis('W','S')||stick(1)),s*(axis('A','D')||stick(0)),s*(axis('Q','E')||stick(2)),axis('F','C')].map(x=>+x.toFixed(3))
 if(String(v)!==oldCommand){oldCommand=String(v);send('input',...v)}
}
function clear(){keys.clear();pointers.clear();oldCommand='0,0,0,0';send('input',0,0,0,0)}
function action(a){
 if((state.upright||state.fallen)&&['policy','trim'].includes(a))return
 if((a==='hind'||a==='recover')&&state.fallen)a=state.recovering?'stop':'recover'

 if(['trail','demo','pause','reset','stop','next','shuffle','bellyTest','rollTest','rig','motors','resample'].includes(a))clear()
 if(a==='push'&&(state.paused||state.edge)){flash('Resume motion before kicking');return}
 send(a)
 if(a==='push')flash('Kick · 45 N · 50 ms',750)
 if(a==='bellyTest')flash('Inverted · Stock chassis',1250)
 if(a==='rollTest')flash('Roll hoops · Tap Self-right',1250)
 if(a==='recover'||a==='reset')flash('')
 if(a==='motors')flash(state.motors?'Standard servos':'Servo simulation · Hops and recovery can fail',2200)
 if(a==='rig')flash(state.rig?'Stock chassis':'Experimental roll hoops',1400)
 if(a==='stop')flash(state.fallen?'Manual control':'Stopping',800)
}
document.querySelectorAll('[data-act]').forEach(b=>b.onclick=()=>action(b.dataset.act))
document.querySelectorAll('[data-scene]').forEach(b=>b.onclick=()=>{clear();send('scene',+b.dataset.scene)})
document.querySelectorAll('#drive button').forEach(b=>{
 b.onpointerdown=e=>{e.preventDefault();b.setPointerCapture(e.pointerId);pointers.set(e.pointerId,b.dataset.key);inputs()}
 b.onlostpointercapture=e=>{pointers.delete(e.pointerId);inputs()}
 b.oncontextmenu=e=>e.preventDefault()
})
for(let k of ['camera','rate'])id(k).onchange=e=>{send(k,+e.target.value);e.target.blur()}
const drag=new Map()
canvas.onpointerdown=e=>{canvas.setPointerCapture(e.pointerId);drag.set(e.pointerId,[e.clientX,e.clientY])}
canvas.onlostpointercapture=e=>drag.delete(e.pointerId)
canvas.onpointermove=e=>{
 let old=drag.get(e.pointerId);if(!old)return
 let [x,y]=[e.clientX,e.clientY]
 if(drag.size===1)send('orbit',(old[0]-x)*.34,(y-old[1])*.3)
 else{let [u,v]=[...drag.values()].find(p=>p!==old);send('zoom',Math.log((Math.hypot(u-old[0],v-old[1])+1)/(Math.hypot(u-x,v-y)+1)))}
 drag.set(e.pointerId,[x,y])
}
canvas.onwheel=e=>{e.preventDefault();send('zoom',e.deltaY*.001)}
canvas.ondblclick=()=>action('home')
id('help').onclick=()=>{clear();id('shortcuts').showModal()}
id('close').onclick=()=>id('shortcuts').close()
id('invert').onclick=()=>{id('shortcuts').close();action('bellyTest')}
id('full').onclick=async()=>{if(document.fullscreenElement)await document.exitFullscreen();else await document.documentElement.requestFullscreen()}
document.onfullscreenchange=()=>setIcon(id('full'),document.fullscreenElement?'minimize':'maximize',document.fullscreenElement?'Exit full screen':'Full screen')
function key(e){return ({ARROWUP:'W',ARROWDOWN:'S',ARROWLEFT:'A',ARROWRIGHT:'D'})[e.key.toUpperCase()]||e.key.toUpperCase()}
window.onkeydown=e=>{
 if(!inView||e.target.tagName==="VIDEO"||e.target.tagName==="A"&&e.key==="Enter")return
 if(e.ctrlKey||e.metaKey||e.altKey||e.target.tagName==='SELECT')return
 let k=key(e)
 if(id('shortcuts').open){if(k==='H')id('shortcuts').close();return}
 if(e.repeat){if(k===' '||e.key.startsWith('Arrow'))e.preventDefault();return}
 if([...keyNames,'SHIFT','C','F'].includes(k)){e.preventDefault();keys.add(k);inputs();return}
 if(k==='H')id('help').click()
 if(k==='ESCAPE'){servoProfile.open=false;action('stop')}
 if((k==='ENTER'||k===' ')&&(e.target.id==='servoSwitch'||servoProfile.contains(e.target))&&e.target.matches(':focus-visible'))return
 if(/^[1-6]$/.test(k))$('[data-scene="'+(k-1)+'"]').click()
 let op={M:'motors',X:'recover',I:'bellyTest',K:'rollTest',U:'hind',T:'next',P:'pause',R:'reset',B:'policy',G:'trim',J:'push',N:'shuffle',ENTER:'demo',' ':'stop',HOME:'home',V:'view'}[k]
 if(op){e.preventDefault();action(op)}
}
window.onkeyup=e=>{keys.delete(key(e));inputs()}
window.onblur=clear
document.onvisibilitychange=()=>{clear();send('hidden',document.hidden)}
canvas.addEventListener('webglcontextlost',()=>flash('Restoring the 3D view…',3000))
canvas.addEventListener('webglcontextrestored',()=>{dirty=true;flash('')})
let inView=true
new IntersectionObserver(([entry])=>{
 inView=entry.isIntersecting
 if(!inView)clear()
 send('hidden',!inView)
}, {threshold:0}).observe(canvas)
const film=$('#film video')
if(film)new IntersectionObserver(([entry])=>{
 if(!entry.isIntersecting)film.pause()
 else if(!matchMedia('(prefers-reduced-motion: reduce)').matches)film.play().catch(()=>{})
},{threshold:.3}).observe(film)
connect()
requestAnimationFrame(update)
