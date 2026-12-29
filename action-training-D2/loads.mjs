import {Simulation} from './simulation.mjs'
import load from '@mujoco/mujoco'
import {joint} from './servo.mjs'
import fs from 'node:fs'
const mj=await load(), s=new Simulation(mj), names=['FL','FR','RL','RR'].flatMap(leg=>['R','H','K'].map(k=>leg+k))
const out={mujoCo:mj.mj_versionString(), dt:s.M.opt.timestep, modelMassKg:s.M.body_mass.reduce((a,b)=>a+b),scenarios:[]}
function sample(name,n){
 const data=names.map(joint=>({joint,tauPeak:0,tauRms:0,speedPeakRadS:0,positiveSpeedPeakRadS:0,msOver0_98Nm:0,msAtMotorBound:0,msAboveNoLoad:0,msAtHardCap:0,tauAtPeakPower:0,peakPowerW:0}))
 const startCOMheight=s.d.subtree_com[5]; const x=s.d.subtree_com[3],y=s.d.subtree_com[4], start=s.clipped
 let peakSumAbsTorque=0
 for(let i=0;i<n;i++){
   const v=joint.map(j=>s.d.qvel[j-1])
   s.tick(1)
   let sum=0
   for (let k=0;k<12;k++){
    const a=data[k], t=s.d.actuator_force[k], m=Math.abs(t), w=Math.abs(v[k]), power=t*v[k]
    sum+=m
    if(a.tauPeak<m){a.tauPeak=m;a.speedAtPeak=v[k];a.powerAtPeak=power;a.msPeak=i}
    a.tauRms+=m*m;a.speedPeakRadS=Math.max(w,a.speedPeakRadS)
    if(power>0)a.positiveSpeedPeakRadS=Math.max(w,a.positiveSpeedPeakRadS)
    if(m>.98)a.msOver0_98Nm++
    if(w>4.712389)a.msAboveNoLoad++
    if(m>=1.599999)a.msAtHardCap++
    if(power>0&&m>=Math.min(1.6,2.94*(1-w/4.712389))-1e-6)a.msAtMotorBound++
    if(power>a.peakPowerW){a.peakPowerW=power;a.tauAtPeakPower=m}
   }
   peakSumAbsTorque=Math.max(peakSumAbsTorque,sum)
 }
 for(const a of data)a.tauRms=Math.sqrt(a.tauRms/n)
 const max=field=>data.reduce((a,b)=>a[field]>b[field]?a:b), state=s.state()
 const row={name,startCOMheight,endCOMheight:s.d.subtree_com[5],ms:n,rig:s.terrain.rig,modelMassKg:s.M.body_mass.reduce((a,b)=>a+b),endStage:state.stage,endTilt:state.tilt,travel:Math.hypot(s.d.subtree_com[3]-x,s.d.subtree_com[4]-y),clippedMs:s.clipped-start,peakSumAbsTorque,data}
 out.scenarios.push(row)
 console.log(name,row.endStage,row.endTilt.toFixed(1),row.travel.toFixed(3),row.clippedMs,...['tauPeak','tauRms','speedPeakRadS','positiveSpeedPeakRadS','msOver0_98Nm','msAtHardCap','peakPowerW'].map(k=>max(k).joint+' '+max(k)[k].toFixed(3)))
}
console.log(out)
s.tick(3000)
sample('stand',2500)
s.manual([1,0,0,0]);sample('full forward',6000)
s.reset(2);s.tick(3000);s.manual([.5,0,0,0]);sample('half forward',6000)
s.reset(2);s.tick(3000);s.manual([1,0,1,0]);sample('turning',6000)
s.reset(2);s.tick(950);s.action('hind');sample('plant',525);sample('rise',1200);s.manual([1,0,0,0]);sample('hind walk',4000);s.action('hind');sample('land',2200)
s.action('rollTest',1);s.tick(2500);s.action('recover');sample('self right',4000)
for (const side of [1,-1]) {
  s.action("rollTest",side);s.tick(2200);s.action("recover");sample("self right 2200 ms side "+side,5000)
}
for (const [cap,rpm] of [[1.6,45],[0.98,45],[0.98,36]]) {
  const suffix=" "+cap+" Nm "+rpm+" rpm"
  if(cap<1.6) {
    const changed=Object.create(mj)
    changed.mj_step=(M,d)=>{
      const ctrl=d.ctrl,v=d.qvel
      for(let k=0;k<12;k++){
        const rate=v[joint[k]-1],limit=rate*ctrl[k]>0?Math.max(0,Math.min(cap,2.94*(rpm/45-Math.abs(rate)/4.712389))):cap
        ctrl[k]=Math.max(-limit,Math.min(limit,ctrl[k]))
      }
      mj.mj_step(M,d)
    }
    s.mj=changed
  }
  s.reset(2);s.tick(1800);s.manual([0,0,0,-16]);s.tick(3200)
  s.manual([0,0,0,5]);sample('raise from crouch'+suffix,2700)
  if (cap<1.6) {
    s.reset(2);s.tick(3000);s.manual([1,0,0,0]);sample('full forward'+suffix,6000)
    s.reset(2);s.tick(950);s.action('hind');s.tick(525);sample('rise'+suffix,1200);s.manual([1,0,0,0]);sample('post-lift'+suffix,3000)
  }
}
s.dispose()
fs.writeFileSync('loads.json',JSON.stringify(out,(k,v)=>typeof v==='number'?+v.toFixed(6):v,2))
