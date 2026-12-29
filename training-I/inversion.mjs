import load from '@mujoco/mujoco'
import {Simulation} from './simulation.mjs'
import {joint} from './servo.mjs'
import fs from 'node:fs'
import assert from 'node:assert/strict'
const s=new Simulation(await load()),cases=[]
for(let [delay,side,cap] of [[0,1,1.6],[800,-1,1.6],[1800,0,1.6],[2500,1,1.6],[3600,-1,1.6],[1800,0,.98],['kick',0,1.6]]){
 if(delay==='kick'){s.reset(2);s.tick(950);s.action('push');s.tick(2101);if(!s.recovery)continue}
 else{
 s.action('bellyTest')
 if(side){
  const a=side*(Math.PI-.16)
  s.d.qpos.set([0,.193*Math.sin(a),.184-.193*Math.cos(a),Math.cos(a/2),Math.sin(a/2),0,0]);s.mj.mj_forward(s.M,s.d)
 }
 s.tick(delay)
 }
 s.M.actuator_forcelimited.fill(1)
 for(let k=0;k<24;k++)s.M.actuator_forcerange[k]=k%2?cap:-cap
 const {M,d,steps}=s,orig=s.state().tilt,q=d.qpos.slice(),v=d.qvel.slice(),stats={delay,side,cap,orig,peak:0,speed:0,movingSpeed:0,contacts:{},nonGround:0,atLimit:0,manual:0,pose:[],kg:M.body_mass.reduce((a,b)=>a+b)}
 s.action('recover')
 assert.deepEqual(q,d.qpos);assert.deepEqual(v,d.qvel)
 for(let k=0;k<5900;k++){
   let prior=d.qvel.slice()
   s.tick(1)
   assert(d.xfrc_applied.every(x=>!x))
   if(!s.recovery&&!stats.manual)stats.manual=k+1
   if(k%100===0)stats.pose.push(+s.state().tilt.toFixed(3))
   let peak=0
   for(let b=0;b<12;b++){
     let rate=prior[joint[b]-1],f=d.actuator_force[b]
     peak=Math.max(peak,Math.abs(f));stats.speed=Math.max(stats.speed,Math.abs(rate))
     if(f*rate>0)stats.movingSpeed=Math.max(stats.movingSpeed,Math.abs(rate))
   }
   stats.peak=Math.max(stats.peak,peak);stats.atLimit+=+(peak>=cap-1e-6)
   if(d.ncon){
     const ar=d.contact
     for(let n=0;n<d.ncon;n++){
       const it=ar.get(n),[a,b]=it.geom
       if(a&&b)stats.nonGround++
       let id=a+'_'+b
       if(!stats.contacts[id])stats.contacts[id]={hits:0,min:0}
       stats.contacts[id].hits++
       stats.contacts[id].min=Math.min(stats.contacts[id].min,it.dist)
       it.delete()
     }
     ar.delete()
   }
 }
 assert(s.M===M&&s.d===d&&steps+5900===s.steps)
 stats.endTilt=s.state().tilt;stats.mode=s.state().stage;stats.feet=s.footContacts()
 if(stats.mode==='Manual'){
  const p=d.subtree_com.slice(3,5)
  s.manual([1,0,0,0]);s.tick(1800);stats.drive=Math.hypot(d.subtree_com[3]-p[0],d.subtree_com[4]-p[1])
 }
 console.log(...[delay,side,cap,orig,stats.peak,stats.mode,stats.endTilt,stats.manual,stats.nonGround,stats.atLimit,stats.drive||0].map(v=>typeof v==='number'?+v.toFixed(3):v))
 cases.push(stats)
}
fs.writeFileSync('inversion-results.json',JSON.stringify(cases,null,2));s.dispose()
