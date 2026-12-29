import {Planner as Prior} from './old-plan.mjs'
import {Planner as Search} from './train-plan.mjs'
import {Planner as Selection} from './dev-plan.mjs'
import {Worker,isMainThread,parentPort} from 'node:worker_threads'
import {Simulation} from './simulation.mjs'
import {Balance} from './policies.mjs'
import load from '@mujoco/mujoco'
import fs from 'node:fs'
import {fileURLToPath} from 'node:url'
import {dirname} from 'node:path'
const dir=dirname(fileURLToPath(import.meta.url))
const read=k=>JSON.parse(fs.readFileSync(dir+'/'+k+'.json','utf8'))
const save=(k,obj)=>fs.writeFileSync(dir+'/'+k+'.json',JSON.stringify(obj,null,k==='nets'?0:2))
const base=read('previous'), names=['fluid','swing','policy']
const RAD=180/Math.PI

// Time in ms, a sequence of local body commands and the terrain seed.
const flat=[
 ['straight',2,427,[[360,''],[3260,'W'],[600,'']]],
 ['arcLeft',2,427,[[1740,'W'],[1800,'WQ'],[700,'W']]],
 ['pivot',2,427,[[350,''],[1780,'Q'],[1750,'E'],[500,'']]],
 ['arcRight',2,427,[[1540,'W'],[1800,'WE'],[700,'W']]],
 ['strafe',2,427,[[1400,'A'],[1100,'W'],[1300,'D']]],
 ['reverse',2,427,[[1650,'S'],[1340,'SQ'],[900,'']]]
]
const terrain=[
 ['ripples',0,427,[[3700,'W']]],
 ['bank',1,427,[[3870,'W']]],
 ['rough',3,427,[[4100,'W']]],
 ['rails',4,427,[[4600,'W']]],
 ['roughTurn',3,947,[[1960,'W'],[1950,'WE']]],
 ['ripplesTurn',0,427,[[1840,'W'],[2020,'WQ']]],
 ['lateralL',5,427,[[2650,'A'],[1510,'W']]],
 ['lateralR',5,427,[[1880,'D'],[1610,'W']]],
 ['cross',1,427,[[2210,'W'],[1190,'WE']]]
]
function cmd(k){return [+k.includes('W')-k.includes('S'),+k.includes('A')-k.includes('D'),+k.includes('Q')-k.includes('E'),0]}
function params(net){return Object.fromEntries(names.map(k=>[k,[net[k][4],net[k][5]]]))}
function patch(n,p){
 const next={...n}
 for(const k of names)next[k]=[...n[k].slice(0,4),...p[k]]
 return next
}
let mj
const cache=new Map()
function episode(def,p,useCache=false){
 const [label,scene,seed,commands,servo=0,sub=3]=def
 const planner=p.legacy?Prior:p.search?Search:p.tuning?Selection:undefined
 const s=new Simulation(mj,scene,seed,{planner,motorSeed:servo,substeps:sub})
 if(!commands.length)s.action('demo')
 s.balance=new Balance(patch(base,p),scene)
 if(s.M.nu!==12||s.M.nv!==(servo?30:18))throw Error('Unexpected plant layout')
 // A deterministic open-loop planner can reuse its computed targets within one training scenario.
 // Physical state, network observations and all torque commands are recomputed every rollout.
 s.shaping=p.shape
 const stats=s.drives?.stats
 if(useCache){
  const key=JSON.stringify([scene,seed,label,commands])
  if(!cache.has(key))cache.set(key,[])
  const bank=cache.get(key),plan=s.plan.bind(s)
  let ptr=0
  s.plan=(i,revised)=>{
   const old=bank[ptr]
   if(old) {
    Object.assign(s,old.state)
    Object.assign(s.p,old.planner)
   }else{
    plan(i,revised)
    const {saved,last,cmd,turnWeight,idleSince}=s,{height,request_height,delta,poses,k,prev}=s.p
    bank.push({state:{saved,last,cmd,turnWeight,idleSince},planner:{height,request_height,delta,poses,k,prev}})
   }
   ptr++
  }
 }
 let tilt2=0,peak=0,rot2=0,lin2=0,ang2=0,prior=0,heading=0,n=0,effort=0,peakSpeed=0
 let previous=new Float64Array(6),acc=new Float64Array(6)
 let peakRms=0,minV=Infinity
 const phases=commands.length?commands:[[s.end,'']]
 const seg=[]
 for(let [ms,key] of phases){
  const input=cmd(key)
  let start=heading,dx=0,dy=0,dt=0,yaw=heading
  for(let i=0;i<ms;i+=10){
   if(commands.length)s.manual(input)
   s.tick(10)
   if(s.recovery||s.edge||!Number.isFinite(s.views.qpos[2])){
    s.dispose();return {label,scene,loss:1e5,failed:true}
   }
   if(servo&&s.steps>=1000){
     peakRms=Math.max(peakRms,s.drives.state.rms)
     minV=Math.min(minV,s.drives.state.load)
   }
   const {qpos:q,qvel:v,ctrl}=s.views
   const h=Math.atan2(2*(q[3]*q[6]+q[4]*q[5]),1-2*(q[5]**2+q[6]**2))
   const tilt=2*RAD*Math.asin(Math.min(1,Math.hypot(q[4],q[5])))
   if(i===ms-1400)yaw=heading
   heading+=RAD*Math.atan2(Math.sin(h-prior),Math.cos(h-prior));prior=h
   let vx=v[0]*Math.cos(h)+v[1]*Math.sin(h),vy=-v[0]*Math.sin(h)+v[1]*Math.cos(h)
   if(ms-i<=1400){dx+=vx;dy+=vy;dt++}

   for(let j=0;j<6;j++){
    const a=(v[j]-previous[j])*100
    previous[j]=v[j]
    const da=.24*(a-acc[j]);acc[j]+=da
    if(s.steps>180){
      if(j<3)lin2+=da*da
      else ang2+=da*da
    }
   }
   for(let j=0;j<12;j++){effort+=ctrl[j]*ctrl[j];peakSpeed=Math.max(peakSpeed,Math.abs(v[j+6]))}
   if(s.steps<=180)continue
   tilt2+=tilt*tilt;peak=Math.max(peak,tilt);rot2+=v[3]**2+v[4]**2
   n++
  }
  seg.push({key,forward:dx/dt*1000,lateral:dy/dt*1000,turn:(heading-yaw)*1000/Math.min(ms,1400),net:heading-start})
 }
 const tilt=Math.sqrt(tilt2/n),rot=Math.sqrt(rot2/n),lin=Math.sqrt(lin2/n)*100,ang=Math.sqrt(ang2/n)*100
 const clips=stats?stats().sat:s.clipped
 const result={peakRms,minV,motor:s.drives?.state,label,scene,servo,sub,over:stats?.().peak,ms:s.steps,heading,tilt,peak,rot,lin,ang,clips,effort:Math.sqrt(effort/(n*12)),peakSpeed,x:s.d.qpos[0],y:s.d.qpos[1],segments:seg}
 s.dispose()
 return result
}
if(!isMainThread){
 mj=await load()
 parentPort.on('message',({p,defs,cache})=>{
  const rows=defs.map(d=>episode(d,p,cache))
  parentPort.postMessage(rows)
 })
}
function loss(row,b){
 if(row.failed)return 10000
 const ratio=(key,floor)=>Math.log((row[key]+floor)/(b[key]+floor))
 const clipCost=.20*ratio("clips",45)
 let tracking=0
 for(let j=0;j<row.segments.length;j++){
   const x=row.segments[j],y=b.segments[j]
   if(y.key==='W')tracking+=.04*(Math.abs(x.turn)-Math.abs(y.turn))
   tracking+=Math.max(0,Math.abs(y.turn)-Math.abs(x.turn)-.6)*.04
   tracking+=Math.max(0,Math.abs(y.forward)-Math.abs(x.forward)-2)*.006
 }
 return .5*ratio('tilt',.1)+.4*ratio('peak',.3)+.55*ratio('rot',.04)+.5*ratio('lin',2)+.5*ratio('ang',10)+.2*ratio('effort',.15)+clipCost+tracking
}
function score(rows,ref,group){
 const deltas=rows.map((row,i)=>loss(row,ref[i]))
 return deltas.reduce((a,b)=>a+b,0)/deltas.length+(group==='terrain'?.38:.15)*Math.max(...deltas)
}
let seed=599137
function rand(){seed^=seed<<13;seed^=seed>>>17;seed^=seed<<5;return ((seed>>>0)+.5)/4294967296}
function gaussian(){return Math.sqrt(-2*Math.log(rand()))*Math.cos(2*Math.PI*rand())}
function mutate(current,keys,scale,sign,noise){
 const q={...current}
 const dz=noise.shape??=current.shape.map(gaussian)
 q.shape=current.shape.map((x,j)=>Math.max(0,Math.min(24,x+dz[j]*sign*scale*6)))
 for(const k of keys){
  const z=noise[k]??=current[k].map(a=>a.map(gaussian))
  const factor=noise[k+'gain']??=current[k][1].map(gaussian)
  q[k]=current[k].map((a,i)=>a.map((x,j)=>{
   const v=i?j:j>>5
   return Math.fround(x+sign*scale*(z[i][j]*(i?.0035:.0045)+factor[v]*x*.055))
  }))
 }
 return q
}
function mean(items,keys){
 const q={...items[0]}
 q.shape=items[0].shape.map((_,j)=>items.reduce((a,b)=>a+b.shape[j],0)/items.length)
 for(const k of keys)q[k]=items[0][k].map((a,i)=>a.map((_,j)=>Math.fround(items.reduce((s,p)=>s+p[k][i][j],0)/items.length)))
 return q
}
async function main(){
 const workers=Number(process.argv[2]||8)
 if(!Number.isInteger(workers)||workers<1||!['train','validate','tune'].includes(process.argv[3])||(process.argv[3]==='tune'&&!['flat','terrain'].includes(process.argv[4]))||(process.argv[3]==='validate'&&!['nets','final'].includes(process.argv[4])))throw Error('Usage: node reproduce.mjs 8 train | tune flat | tune terrain | validate nets | validate final')
 const pool=Array.from({length:workers},()=>new Worker(new URL(import.meta.url)))
 async function batch(items){
  const out=[];let next=0
  await Promise.all(pool.map(async worker=>{
   while(next<items.length){
    let i=next++
    out[i]=await new Promise(resolve=>{worker.once('message',resolve);worker.postMessage(items[i])})
   }
  }))
  return out
 }
 const [mode,group]=process.argv.slice(3)
 const tune=mode==='tune',idx=group==='flat'?0:1
 const defs=tune?[
  ...(!idx?[
   ['dash',2,427,[[410,''],[3360,'W']]],
   ['arcL',2,427,[[1490,'W'],[2090,'WQ']]],
   ['steer',2,427,[[1520,'WQ'],[1800,'WE']]],
   ['dance',2,427,[[1020,'E'],[1140,'D'],[1070,'S']]],
   ['pivot',2,427,[[2030,'Q'],[1350,'E']]],
   ['shift',2,427,[[720,'W'],[1300,'D'],[1200,'A']]]
  ]:[
   ['hills',3,491,[[4250,'W']]],
   ['rails',4,6617,[[4400,'W']]],
   ['ripples',0,427,[[1980,'W'],[1720,'WE']]],
   ['bank2',1,427,[[1310,'D'],[1760,'W']]],
   ['slope',3,404,[[1550,'D'],[2270,'W']]],
   ['hills2',3,1331,[[1970,'W'],[1980,'WQ']]]
  ]).map((d,i)=>['dev'+d[0],...d.slice(1),29674+81173*i,4]),
  ...(!idx?flat:terrain)
 ]:[
 ['sprint',2,427,[[500,''],[5450,'W'],[730,'']]],
 ['movingL',2,427,[[1870,'W'],[3520,'WQ'],[710,'W']]],
 ['movingR',2,427,[[1590,'W'],[3470,'WE'],[1180,'W']]],
 ['pivotBoth',2,427,[[2650,'Q'],[3170,'E'],[590,'']]],
 ['strafe',2,427,[[2730,'A'],[3050,'D']]],
 ['reverse',2,427,[[1600,'S'],[1460,'SE'],[1350,'W'],[1140,'WQ']]],
 ['zigzag',2,427,[[2400,'WE'],[2110,'WQ'],[1050,'W']]],
 ['stop',2,427,[[1420,'W'],[1330,''],[1350,'D'],[1370,'']]],
 ['ripple',0,427,[[3820,'W'],[2210,'WE']]],
 ['bank',1,427,[[3970,'W'],[2300,'WQ']]],
 ['bank2',1,427,[[2030,'D'],[1920,'A'],[1690,'W']]],
 ['slalomTest',5,427,[[3020,'D'],[2160,'W']]],
 ...[6731,7116,591,72051,7632,1942].map((v,i)=>['hills'+i,3,v,[[3600,'W'],[2700,['W','WE','WQ'][i%3]]]]),
 ...[427,919,4343,7135,39103,277].map((v,i)=>['rails'+i,4,v,[[4600,'W'],[1970,['W','WE','WQ'][i%3]]]])
 ]
 const jobs=[]
 if(mode==='train'){
 const start=performance.now(),log=[]
 const groups={
   terrain:[['hills',3,195,[[3220,'W']]],['rails',4,6684,[[3650,'W']]],['side',0,427,[[970,'A'],[1360,'D'],[950,'W']]],['bank',1,427,[[1730,'W'],[1500,'WE']]],['hillArc',3,9164,[[1780,'W'],[1450,'WQ']]],['slalom',5,427,[[1600,'D'],[1480,'W']]]],
   flat:[['forward',2,427,[[360,''],[2700,'W']]],['arc',2,427,[[1370,'W'],[1750,'WQ']]],['pivot',2,427,[[1450,'Q'],[1600,'E']]],['right',2,427,[[1120,'W'],[1660,'WE'],[450,'W']]],['lateral',2,427,[[1360,'D'],[1240,'A'],[630,'W']]],['back',2,427,[[1670,'S'],[1290,'SQ']]]]
 }
 let out={...base,shaping:[[0,0,0],[0,0,0]]}
 for(const group of ['terrain','flat']){
  const idx=group==='flat'?0:1,keys=idx?['policy']:['fluid','swing']
  seed=idx?12015:56034
  const baseline={...params(base),shape:[0,0,0]}
  let current={...params(out),shape:out.shaping[idx]},center={...current,shape:[5,5,5]}
  const gens=idx?14:16
  for(let g=0;g<gens;g++){
   const defs=groups[group].map((d,i)=>[...d,((i+g)%4<2)?(6901231+i*9637+g*81199):0,3])
   const pop=[center,current,baseline],scale=.91-.66*g/Math.max(1,gens-1)
   for(let i=0;i<4;i++){
    const z={}
    pop.push(mutate(center,keys,scale,1,z),mutate(center,keys,scale,-1,z))
   }
   const tests=await batch(pop.map(p=>({p:{...p,search:!idx},defs,cache:true})))
   const ref=tests[2]
   if(g===0)console.log(group,'baseline',ref.map(r=>[r.label,r.tilt?.toFixed(2),r.clips,r.over?.toFixed(2)]))
   const ranked=tests.map((a,i)=>({i,value:score(a,ref,group)})).sort((a,b)=>a.value-b.value)
   center=mean(ranked.slice(0,4).map(c=>pop[c.i]),keys)
   const win=ranked[0]
   current=pop[win.i]
   out=patch(out,current);out.shaping[idx]=current.shape
   save('trained',out)
   save(group+'-g'+g,out)
   log.push({group,g,choice:win.i,shape:current.shape,ranked,defs,ref,rows:tests[win.i]})
   save('progress',log)
   console.log(group,g+1,win.value.toFixed(4),current.shape.map(x=>x.toFixed(2)),Math.round((performance.now()-start)/1e3)+'s')
  }
 }
 }else if(tune){
   const cs=['previous',...Array.from({length:group==='flat'?16:14},(_,i)=>group+'-g'+i)]
   for(const name of cs){
    const net=read(name),p={...params(net),tuning:true,shape:net.shaping?.[idx]||[0,0,0]}
    jobs.push({p,defs,cache:true})
   }
   const all=await batch(jobs)
   const ranked=all.map((a,i)=>({name:cs[i],score:score(a,all[0],group),nom:score(a.slice(6),all[0].slice(6),group),real:score(a.slice(0,6),all[0].slice(0,6),group),shape:jobs[i].p.shape})).sort((a,b)=>a.score-b.score)
   console.table(ranked.map(x=>[x.name,...[x.score,x.nom,x.real,...x.shape].map(v=>+v.toFixed(3))]))
   save('ranking-'+group,{ranked,all})
 }else{
   for(const a of [0,1,2,3]){
    const suite=defs.map((d,i)=>[...d,a?(3866531+717011*a+i*73549):0,a===3?4:a?8:1])
    for(const name of ['previous',group]){
     const net=read(name)
     const all=(await batch(suite.map(d=>({p:{...params(net),legacy:name==='previous',shape:net.shaping?.[d[1]===2?0:1]||[0,0,0]},defs:[d],cache:false})))).flat()
     console.log(name,a,all.filter(x=>x.failed).map(x=>x.label),all[0].tilt)
     save(name+'-pass'+a,all)
    }
   }
 }
 await Promise.all(pool.map(w=>w.terminate()))
}
if(isMainThread)await main()
