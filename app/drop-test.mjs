import load from '@mujoco/mujoco'
import {servoStep} from './servo.mjs'
import belly from './belly.json' with {type:'json'}
import {Simulation} from './simulation.mjs'

import {course} from './world.mjs'
import down from './down.json' with {type:'json'}
import fs from 'node:fs'
import assert from 'node:assert/strict'
const [mode='train',set='0',size='18',single]=process.argv.slice(2), n=Number(size)
const mj=await load(),s=new Simulation(mj)
if(mode==='train')fs.mkdirSync('env',{recursive:true})
const saved=[],res=[]
let random=8255+28871*Number(set)
const rnd=()=>((random=(Math.imul(random,1664525)+1013904223)>>>0)/4294967296)
const qmul=([w,x,y,z],[a,b,c,d])=>[w*a-x*b-y*c-z*d,w*b+x*a+y*d-z*c,w*c+y*a+z*b-x*d,w*d+z*a+x*c-y*b]
function drop(scene,seed,i){
 s.seed=seed;s.reset(scene,1,false)
 const {d}=s
 const x=scene===4?.33+.22*rnd():scene===5?.12+.025*rnd():.32+.47*rnd(),y=(rnd()-.5)*.28
 const yaw=2*Math.PI*rnd(),ang=(i%3===0?1.57:i%3===1?-1.57:Math.PI)+(rnd()-.5)*.48
 const pitch=(rnd()-.5)*.33
 const q=qmul(qmul([Math.cos(yaw/2),0,0,Math.sin(yaw/2)],[Math.cos(pitch/2),0,Math.sin(pitch/2),0]),[Math.cos(ang/2),Math.sin(ang/2),0,0])
 d.qpos.set([0,0,0,...q,...down.stance]);mj.mj_forward(s.M,d)
 const R=d.xmat
 d.qpos.set([x-R[11]*.19,y-R[14]*.19,.29+(scene===5?.14:0)-R[17]*.19])
 mj.mj_forward(s.M,d)
 assert.equal(d.ncon,0)
 s.tick(1500)
}
for(const scene of single?[Number(single)]:[0,1,3,4,5]){
 for(let i=0;i<n;i++){
  const seed=(scene===3||scene===4)?9000+500*Number(set)+i:427
  drop(scene,seed,i)
  const tag=scene+'-'+seed
  if(mode==='train')fs.writeFileSync('env/'+tag+'.xml',course(scene,seed).xml)
  let d=s.d
  const ori=()=>[...d.xmat.slice(15,18)].map(v=>+v.toFixed(3))
  const start=ori()
  if(start[2]>.9)continue
  const q=d.qpos.slice(),v=d.qvel.slice(),rev=s.revision
  if(mode==='train'){
    // Capture the original 00befcc starting state, including the first 1 ms
    // of the rock when the baseline triggered exactly at 1050 ms.
    for(let t=1;t<=1050;t++){
      const w=Math.min(1,t/850),b=w*w*(3-2*w)
      const begin=t===1050&&d.xmat[17]<-.97&&Math.abs(d.qvel[3])<.08
      servoStep(s,down.stance.map((v,j)=>begin?belly[0][1+j%6]:v*(1-b)+v*b))
    }
    saved.push({scene,seed,i,tag,start,ori:ori(),x:[...d.qpos,...d.qvel]})
    continue
  }
  s.action('recover')
  assert.deepEqual(d.qpos,q);assert.deepEqual(d.qvel,v)
  let ms=0,steps=[],last='',looks=0,depth=0,torque=0,repeat=false
  const t0=d.time
  for(;ms<12000&&s.recovery?.active;ms++){
   let rec=s.recovery
   s.step()
   repeat||=!!rec.retry
   {
    for(const f of d.actuator_force)torque=Math.max(torque,Math.abs(f))
    assert(!d.xfrc_applied.some(Boolean)&&!d.qfrc_applied.some(Boolean))
    if(d.ncon){
     const list=d.contact
     for(let j=0;j<d.ncon;j++){
      const c=list.get(j)
      depth=Math.max(depth,-1000*c.dist)
      c.delete()
     }
     list.delete()
    }
   }
   if(last!==rec.stage){steps.push([ms,rec.stage,rec.choice??null]);last=rec.stage}
   looks=rec.probes||looks
  }
  assert(s.revision===rev&&s.d===d)
  assert(torque<=1.600001&&Math.abs(d.time-t0-ms/1000)<1e-7)
  const end=ori(),ok=!s.recovery&&end[2]>.89
  let mm=0
  if(ok){
   let init=d.subtree_com.slice(3,5)
   s.manual([.75,0,0,0]);s.tick(950)
   mm=Math.round(1000*Math.hypot(d.subtree_com[3]-init[0],d.subtree_com[4]-init[1]))
  }
  res.push({depthMm:+depth.toFixed(3),torque,repeat,scene,seed,i,start,steps,ms,looks,end,ok,mm,stood:ok&&!s.recovery&&d.xmat[17]>.89})
  console.log(scene,i,start.join(' '),ms,ok,mm,end.join(' '),looks)
 }
}
fs.writeFileSync((mode==='train'?'states':mode)+set+(single?'-'+single:'')+'.json',JSON.stringify(mode==='train'?saved:res))
s.dispose()
