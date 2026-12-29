import load from '@mujoco/mujoco'
import {Simulation} from './simulation.mjs'
import fs from 'node:fs'
import {Worker,isMainThread,parentPort,workerData} from 'node:worker_threads'
const cases=['','W','A','S','D','Q','E','WQ','WE','WA','WD','SQ','SE','SA','SD','AQ','AE','DQ','DE','WAQ','WAE','WDQ','WDE','SDE','SAQ']
if(isMainThread){
 const n=+(process.argv[2]||5)
 const out=(await Promise.all(Array.from({length:8},(_,i)=>new Promise((resolve,reject)=>{
  const w=new Worker(new URL(import.meta.url),{workerData:{i,n}})
  w.on('message',resolve);w.on('error',reject)
 })))).flat()
 const failures=out.filter(x=>x.fail||x.bad||x.flight<20)
 console.log('trials',out.length,'failed',out.filter(x=>x.fail).length,'bad contacts',out.filter(x=>x.bad).length,'min flight',Math.min(...out.map(x=>x.flight)),'max pitch error',Math.max(...out.map(x=>x.peak)))
 for(let x of failures.slice(0,8)){let {at,drop,...r}=x;console.log(JSON.stringify(r))}
 fs.writeFileSync('trial.json',JSON.stringify(out))
}else{
const s=new Simulation(await load())
function cmd(k){s.manual(['W','A','Q'].map((key,i)=>+k.includes(key)-k.includes('SDE'[i])).concat(0))}
let seed=workerData.i+1
const rand=()=>((seed=(seed*1664525+1013904223)>>>0)/4294967296)
const list=[]
for(let i=0;i<workerData.n;i++){
 let route=[],run=n=>Math.floor(rand()*n),pick=()=>cases[run(cases.length)]
 if(i%4===0)s.reset(2)
 const pre=pick(),time=100+run(1800);cmd(pre);s.tick(time)
 const rev=s.revision,prev=s.steps,old=s.d
 s.action('hind')
 const down=1820+run(3650)
 let g=s.hind,d=s.d,bad=0,flight=0,air=0,peak=0,next=0,fail='',stage='',at=[],drop=[],land=0,first=''
 for(let t=0;t<down+2240;t++){
  if(t===next){const key=pick();cmd(key);route.push([t,key]);next+=135+run(920)}
  if(t===down)s.action('hind')
  try{s.tick(1)}catch(e){console.log(workerData.i,t,pre,time,g.done,g.stage,d.qpos.length,d.qpos[2],s.views.qpos.length,route);throw e}
  if(s.revision!==rev||s.steps!==prev+t+1||s.d!==old||Math.abs(d.time-.001*s.steps)>.00001)throw Error('physics reset')
  if(g.count>0&&g.count<1200){air=d.ncon?0:air+1;flight=Math.max(flight,air)}
  if(g.count===1200&&!at.length)at=[...d.qpos,...d.qvel]
  if(g.desc===2)drop=g.before
  if(g.count>1200&&!g.desc){peak=Math.max(peak,Math.abs(g.pitch-1.098));if(g.z<.16||peak>.43){fail='fall '+t;break}}
  for(let j=0;j<d.ncon;j++){let ar=d.contact,it=ar.get(j),[a,b]=it.geom;it.delete();ar.delete();if(!((a===0&&s.toes.includes(b))||(b===0&&s.toes.includes(a)))){if(!bad)first=[t,b];bad++}}
  if(g.done&&!land)land=t
 }
 if(!fail&&(!land||s.state().tilt>12))fail='landing'
 list.push({i:workerData.i+'-'+i,pre,time,pulse:g.pulse,best:g.best,route,fail,bad,first,flight,peak,down,land,at,drop})
 if(fail)s.reset(2)
}
s.dispose();parentPort.postMessage(list)
}



