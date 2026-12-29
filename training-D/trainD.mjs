/**
 * Fixed-foot S8 balance policy fine tuning.
 * Node 22+ with @mujoco/mujoco 4.2.0. No browser or server required.
 * Place beside the browser app simulation.mjs, with original.json as the source checkpoint.
 * node trainD.mjs [workers]   or   node trainD.mjs [workers] --evaluate
 */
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
const base=read('original'), names=['fluid','swing','policy']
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
const unseen=[
 ['curveL',2,427,[[2240,'W'],[3600,'WQ'],[1800,'W']]],
 ['curveR',2,427,[[2240,'W'],[3600,'WE'],[1800,'W']]],
 ['tapL',2,427,[[2240,'W'],[100,'WQ'],[2200,'W']]],
 ['tapR',2,427,[[2360,'W'],[100,'WE'],[2200,'W']]],
 ['pivotL',2,427,[[400,''],[3600,'Q'],[1650,'']]],
 ['pivotR',2,427,[[400,''],[3600,'E'],[1650,'']]],
 ['fast',2,427,[[410,''],[6350,'W'],[1350,'']]],
 ['switch',2,427,[[1610,'WQ'],[2780,'WE'],[1460,'W']]],
 ['hillsA',3,325,[[6450,'W']]],
 ['hillsB',3,933,[[6170,'W']]],
 ['hillsC',3,844,[[3260,'W'],[3100,'WQ']]],
 ['hillsD',3,319,[[3250,'W'],[3180,'WE']]],
 ['bankCurve',1,427,[[3100,'W'],[2450,'WE']]],
 ['ripplesZig',0,427,[[2510,'WQ'],[2800,'WE']]],
 ['side',5,427,[[3080,'D'],[2450,'W']]],
 ['sideL',5,427,[[2600,'A'],[2950,'W']]],
 ['loose1',3,1852,[[2000,'W'],[2150,'WQ'],[2100,'W']]],
 ['loose2',3,1017,[[2500,'W'],[1950,'WE'],[1750,'W']]],
 ['loose3',3,642,[[4500,'W']]],
 ['loose4',3,14,[[2500,'A'],[2400,'W']]]
]
const demo=[0,1,2,3,4,5].map(i=>['demo'+i,i,427,[]])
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
 const [label,scene,seed,commands]=def
 const s=new Simulation(mj,scene,seed)
 if(!commands.length)s.action('demo')
 s.balance=new Balance(patch(base,p),scene)
 if(s.M.nu!==12||s.M.nv!==18)throw Error('Expected a free body plus twelve hinge joints')
 // A deterministic open-loop planner can reuse its computed targets within one training scenario.
 // Physical state, network observations and all torque commands are recomputed every rollout.
 if(useCache){
  if(!cache.has(label))cache.set(label,[])
  const bank=cache.get(label),plan=s.plan.bind(s)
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
 const clips=s.clipped
 const result={label,scene,ms:s.steps,heading,tilt,peak,rot,lin,ang,clips,effort:Math.sqrt(effort/(n*12)),peakSpeed,x:s.d.qpos[0],y:s.d.qpos[1],segments:seg}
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
 const clipCost=.30*(Math.sqrt(row.clips/25)-Math.sqrt(b.clips/25))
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
 for(const k of keys)q[k]=items[0][k].map((a,i)=>a.map((_,j)=>Math.fround(items.reduce((s,p)=>s+p[k][i][j],0)/items.length)))
 return q
}
async function main(){
 const workers=Number(process.argv[2]||8),validate=process.argv.includes('--evaluate')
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
 async function evaluate(p,defs){
  return (await batch(defs.map(d=>({p,defs:[d],cache:false})))).flat()
 }
 const trainLog=[]
 const start=performance.now()
 let current=params(base)
 const ref=await evaluate(current,[...flat,...terrain])
 save('baseline-train',ref)
 console.log('Baseline',ref.map(x=>[x.label,x.tilt?.toFixed(2),x.clips]))
 if(validate)current=params(read('nets'))
 else for(const [group,defs,keys,offset,generations] of [['terrain',terrain,['policy'],6,12],['flat',flat,['fluid','swing'],0,16]]) {
  // Independent seeds reproduce the chosen terrain and flat populations.
  seed=group==='terrain'?599137:-1769754645
  const refs=ref.slice(offset,offset+defs.length)
  let best=0,center=current
  for(let g=0;g<generations;g++){
    const pop=[center,current]
    const scale=group==='terrain'?0.82-.62*g/Math.max(1,generations-1):1.05-.78*g/Math.max(1,generations-1)
    for(let i=0;i<7;i++){
      const z={}
      pop.push(mutate(center,keys,scale,1,z),mutate(center,keys,scale,-1,z))
    }
    const tests=await batch(pop.map(p=>({p,defs,cache:true})))
    const ranked=tests.map((a,i)=>({i,value:score(a,refs,group)})).sort((a,b)=>a.value-b.value)
    center=mean(ranked.slice(0,4).map(c=>pop[c.i]),keys)
    const win=ranked[0]
    if(win.value<best){
      current=pop[win.i];best=win.value
      save('nets',patch(base,current))
    }
    const entry={group,generation:g+1,best,mean:ranked.reduce((a,b)=>a+b.value,0)/pop.length}
    trainLog.push(entry)
    console.log(group,g+1,best.toFixed(5),Math.round((performance.now()-start)/1000)+'s')
    save('learning',trainLog)
  }
 }
 if(!validate)save('nets',patch(base,current))
 const trained=await evaluate(current,[...flat,...terrain])
 save('tuned-train',trained)
 const before=await evaluate(params(base),[...unseen,...demo])
 const after=await evaluate(current,[...unseen,...demo])
 save('before',before);save('after',after)
 for(let i=0;i<before.length;i++)console.log(before[i].label,before[i].tilt?.toFixed(3),after[i].tilt?.toFixed(3),before[i].clips,after[i].clips)
 await Promise.all(pool.map(w=>w.terminate()))
}
if(isMainThread)await main()
