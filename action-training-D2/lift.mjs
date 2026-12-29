import load from '@mujoco/mujoco'
import {Simulation} from './simulation.mjs'
import {servoStep,joint} from './servo.mjs'
import fs from 'node:fs'
const mj=await load(), runs=[]
for(const mass of [0]) {
 const s=new Simulation(mj),{M,d}=s
 const save=d.qpos.slice()
 M.body_mass[1]+=mass
 M.actuator_forcelimited.fill(1)
 for(let k=0;k<24;k++)M.actuator_forcerange[k]=k%2?.98:-.98
 mj.mj_setConst(M,d)
 d.qpos.set(save)
 mj.mj_forward(M,d)
 s.tick(2000)
 const stand=joint.map(j=>d.qpos[j]),crouch=stand.map((v,k)=>k%3===1?1.12:k%3===2?-2.02:v)
 let rows=[]
 function rec(label,n,step){
   let peak=0,msLimited=0,speed=0,tilt=0,contact=4,request=0
   const h=()=>1000*d.site_xpos[2],start=h(),x=d.subtree_com[3],y=d.subtree_com[4]
   for(let i=0;i<n;i++){
     const v=joint.map(j=>d.qvel[j-1])
     step(i)
     peak=Math.max(peak,...d.actuator_force.map(Math.abs))
     request=Math.max(request,...d.ctrl.map(Math.abs))
     if(d.ctrl.some(t=>Math.abs(t)>.980001))msLimited++
     speed=Math.max(speed,...v.map((w,k)=>w*d.actuator_force[k]>0?Math.abs(w):0))
     tilt=Math.max(tilt,Math.acos(Math.min(1,d.xmat[17]))*180/Math.PI)
     contact=Math.min(contact,s.footContacts().reduce((a,b)=>a+b,0))
   }
   rows.push({label,n,start,end:h(),peak,request,msLimited,speed,tilt,contact,travel:Math.hypot(d.subtree_com[3]-x,d.subtree_com[4]-y),mode:s.state().stage})
 }
 const blend=(a,b)=>i=>{let f=Math.min(1,i/1200);f=f*f*(3-2*f);servoStep(s,a.map((v,k)=>v+(b[k]-v)*f))}
 rec('lower',1700,blend(stand,crouch))
 rec('lift',1700,blend(crouch,stand))
 rec('settle',1450,()=>s.tick(1))
 s.manual([1,0,0,0]);rec('walk',6000,()=>s.tick(1))
 s.manual([1,0,1,0]);rec('turn',4000,()=>s.tick(1))
 const result={additionalKg:mass,kg:M.body_mass.reduce((a,b)=>a+b),rows}
 console.log(result.kg,rows.map(r=>[r.label,r.start,r.end,r.peak,r.msLimited,r.tilt,r.contact,r.travel].map(x=>typeof x=='number'?+x.toFixed(3):x)))
 runs.push(result)
 s.dispose()
}
fs.writeFileSync('lift.json',JSON.stringify(runs,null,2))
