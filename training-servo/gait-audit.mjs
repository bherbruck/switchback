// Place next to simulation.mjs. Run node gait-audit.mjs output.json [baseline.json].
// Commands are [ms,forward,lateral,yaw] with zero height offset, no rig and the app's actual control path.
import load from '@mujoco/mujoco'
import {Simulation} from './simulation.mjs'
import fs from 'node:fs'
import {resolve} from 'node:path'
import {createHash} from 'node:crypto'

const mj=await load(),deg=180/Math.PI
const [output='gait-audit.json',reference]=process.argv.slice(2)
const baseline=reference?JSON.parse(fs.readFileSync(reference,'utf8')):null
if(reference&&resolve(output)===resolve(reference))throw Error('Choose different output and reference paths')
const routes=[
  ['straight',2,427,[[6000,1,0,0]]],
  ['steer',2,427,[[1100,1,0,0],[2300,1,0,1],[2500,1,0,-1],[1300,1,0,0]]],
  ['lateral',2,427,[[2500,0,1,0],[2500,0,-1,0],[1800,-1,0,0]]],
  ['mixed',2,427,[[1800,1,1,0],[1900,1,-1,-1],[1750,0,1,1],[2100,-1,-1,-1]]],
  ['ripples',0,427,[[5800,1,0,0],[1700,1,0,1]]],
  ['bank',1,427,[[3400,1,0,0],[1800,0,1,0],[1700,1,0,-1]]],
  ['hills',3,427,[[3600,1,0,0],[1850,1,0,1],[1800,1,0,-1]]],
  ['hills2',3,51193,[[5800,1,0,0]]],
  ['rails',4,427,[[7400,1,0,0]]],
]
function metrics(){return {n:0,sq:0,sum:0,peak:0}}
function add(m,x){m.n++;m.sq+=x*x;m.sum+=x;m.peak=Math.max(m.peak,Math.abs(x))}
function stats(m){
 const mean=m.sum/(m.n||1),ms=m.sq/(m.n||1)
 return {mean,rms:Math.sqrt(ms),std:Math.sqrt(Math.max(0,ms-mean**2)),peak:m.peak}
}
function rates(){return {forward:metrics(),lateral:metrics(),yaw:metrics(),vertical:metrics()}}
function summary(r){return Object.fromEntries(Object.entries(r).map(([k,m])=>[k,stats(m)]))}
function worst(joints,key){return joints.reduce((a,b)=>key(a)>=key(b)?a:b)}
function run([name,scene,seed,commands]){
 const s=new Simulation(mj,scene,seed),{M,d}=s
 if(M.nv!==18||M.nu!==12||Math.abs(M.opt.timestep-.001)>1e-10)throw Error('Expected 12 servos and 1 kHz MuJoCo')
 const joint=Array.from({length:M.nu},(_,i)=>{
  const a=M.actuator(i),id=a.name;a.delete()
  return {id,kind:['roll','hip','knee'][i%3],overMs:0,longestMs:0,streakMs:0,torque:metrics(),velocity:metrics(),powered:metrics(),error:metrics(),slew:metrics()}
 })
 const slip=metrics(),drift=metrics(),path=metrics(),stance=metrics(),tilt=metrics(),pitchRollRate=metrics(),rate=metrics(),gyroDelta=metrics(),all=rates(),phases=[]
 let elapsed=0,anyOverMs=0,airMs=0,otherGroundMs=0,fail=null
 const jac=new mj.DoubleBuffer(3*M.nv),force=new mj.DoubleBuffer(6),v=new Float64Array(M.nv),q=new Float64Array(M.nq),prior=new Float64Array(12)
 const contact=Array.from({length:4},()=>({ms:0,x:0,y:0,l:0}))
 const estimate={tp:0,fp:0,tn:0,fn:0}
 const load=new Float64Array(4),vt=new Float64Array(4),geomBody=M.geom_bodyid
 s.tick(900)
 const com=d.subtree_com,R=d.xmat,pos=d.geom_xpos,T=d.actuator_force,cut=s.clipped
 let x=com[3],y=com[4],z=com[5],heading=Math.atan2(R[12],R[9]),wx=0,wy=0,wz=0
 outer:for(const [duration,f,l,r] of commands){
   const phase=rates(),steady=rates(),seg={cmd:[f,l,r],ms:0,all:phase,steady}
   phases.push(seg)
   s.manual([f,l,r,0])
   for(let i=0;i<duration;i++){
    v.set(d.qvel);q.set(d.qpos);s.tick(1)
    if(s.recovery||s.edge||!Number.isFinite(d.qpos[0])){fail=s.edge?'edge':s.recovery?'fall':'nonfinite';break outer}
    elapsed++; seg.ms++
    const h=Math.atan2(R[12],R[9]),dx=com[3]-x,dy=com[4]-y
    const a=1e6*(dx*Math.cos(h)+dy*Math.sin(h)),b=1e6*(-dx*Math.sin(h)+dy*Math.cos(h)),c=1e3*deg*Math.atan2(Math.sin(h-heading),Math.cos(h-heading)),e=1e6*(com[5]-z)
    for(const m of [all,phase,i>=750?steady:null]){
      if(m){add(m.forward,a);add(m.lateral,b);add(m.yaw,c);add(m.vertical,e)}
    }
    x=com[3];y=com[4];z=com[5];heading=h
    add(tilt,deg*Math.acos(Math.max(-1,Math.min(1,R[17]))))
    add(pitchRollRate,Math.hypot(v[3],v[4]));add(rate,Math.hypot(v[3],v[4],v[5]))
    if(elapsed>1)add(gyroDelta,Math.hypot(v[3]-wx,v[4]-wy,v[5]-wz))
    wx=v[3];wy=v[4];wz=v[5]
    let over=false
    for(let k=0;k<M.nu;k++){
      const j=joint[k],t=T[k],w=v[k+6]
      add(j.torque,t);add(j.velocity,w);add(j.error,deg*(s.target[k]-q[7+k]))
      if(t*w>0)add(j.powered,w)
      if(elapsed>1)add(j.slew,t-prior[k]);prior[k]=t
      if(Math.abs(t)>.98){j.overMs++;over=true;j.longestMs=Math.max(j.longestMs,++j.streakMs)}else j.streakMs=0
    }
    if(over)anyOverMs++
    // mj_step retains contact frames, Jacobian data and actuator force at the pre-step pose.
    // Use the saved pre-step velocity so a rolling foot is not mistaken for a sliding foot.
    const list=d.contact
    load.fill(0);vt.fill(0)
    let other=false
    for(let j=0;j<d.ncon;j++){
      const p=list.get(j),[g1,g2]=p.geom,g=geomBody[g1]===0?g2:geomBody[g2]===0?g1:-1
      if(g>=0){
        mj.mj_contactForce(M,d,j,force)
        const f=force.GetView()[0],k=s.toes.indexOf(g)
        if(k<0&&f>=1)other=true
        if(k>=0&&f>0){
          // Force-weight over all ground facets touching this toe in the same sample.
          mj.mj_jac(M,d,jac,null,Array.from(p.pos),geomBody[g])
          const J=jac.GetView(),normal=p.frame,N=M.nv
          let u=0,w=0,t=0
          for(let a=0;a<N;a++){u+=J[a]*v[a];w+=J[a+N]*v[a];t+=J[a+2*N]*v[a]}
          const vn=u*normal[0]+w*normal[1]+t*normal[2]
          vt[k]+=f*1e3*Math.sqrt(Math.max(0,u*u+w*w+t*t-vn*vn));load[k]+=f
        }
      }
      p.delete()
    }
    list.delete()
    if(other)otherGroundMs++
    let feet=0
    for(let k=0;k<4;k++){
      const a=contact[k],g=3*s.toes[k]
      if(s.support?.loaded){
        const predicted=s.support.loaded[k]
        estimate[load[k]>=1?(predicted?'tp':'fn'):(predicted?'fp':'tn')]++
      }
      if(load[k]>=1){
        feet++
        if(!a.ms){a.x=pos[g];a.y=pos[g+1];a.l=0}
        a.ms++;a.dx=pos[g]-a.x;a.dy=pos[g+1]-a.y
        const speed=vt[k]/load[k]
        add(slip,speed);a.l+=speed*.001
      }else if(a.ms){
        if(a.ms>=25){add(stance,a.ms);add(path,a.l);add(drift,1000*Math.hypot(a.dx,a.dy))}
        a.ms=0
      }
    }
    if(!feet)airMs++
   }
 }
 const clippedMs=s.clipped-cut
 jac.delete();force.delete();s.dispose()
 for(const j of joint){delete j.streakMs;for(const k of ['torque','velocity','powered','error','slew'])j[k]=stats(j[k])}
 const knees=joint.filter(j=>j.kind==='knee')
 const {tp,fp,fn}=estimate
 estimate.precision=tp/(tp+fp||1);estimate.recall=tp/(tp+fn||1);estimate.f1=2*tp/(2*tp+fp+fn||1)
 const result={name,scene,seed,elapsed,fail,clippedMs,anyOverMs,otherGroundMs,airMs,loadedFootMs:slip.n,stanceCount:stance.n,stanceMs:stats(stance),slip:stats(slip),path:stats(path),drift:stats(drift),tilt:stats(tilt),pitchRollRate:stats(pitchRollRate),rate:stats(rate),gyroDelta:stats(gyroDelta),...summary(all),phases:phases.map(p=>({...p,all:summary(p.all),steady:summary(p.steady)})),joint,
 worstOver:worst(joint,j=>j.overMs).id,worstRms:worst(joint,j=>j.torque.rms).id,worstKneeOver:worst(knees,j=>j.overMs).id,worstKneeRms:worst(knees,j=>j.torque.rms).id}
 if(estimate.tp+estimate.tn+estimate.fp+estimate.fn)result.support=estimate
 return result
}
const hashes=Object.fromEntries(['planner.mjs','simulation.mjs','servo.mjs','world.mjs','worlds.json','policies.mjs','nets.json'].map(f=>[f,createHash('sha256').update(fs.readFileSync(new URL(f,import.meta.url))).digest('hex')]))
if(baseline&&JSON.stringify(baseline.routes)!==JSON.stringify(routes))throw Error('Baseline commands differ')
const results=[]
for(const route of routes){
 const r=run(route);results.push(r)
 const j=r.joint.find(j=>j.id===r.worstOver),k=r.joint.find(j=>j.id===r.worstRms),m=r.joint.find(j=>j.id===r.worstKneeOver)
 console.log(r.name, r.fail||'ok', 'v',r.forward.mean.toFixed(1),'slip',r.slip.mean.toFixed(1),'joint',j.id,j.overMs,'knee',m.id,m.overMs,'rms',k.id,k.torque.rms.toFixed(3),'clip',r.clippedMs)
}
function reduce(r){
 const knees=r.joint.filter(j=>j.kind==='knee')
 const max=(fn,js=r.joint)=>Math.max(...js.map(fn))
 return {
   forwardMmS:r.forward.mean,lateralMmS:r.lateral.mean,yawDegS:r.yaw.mean,
   verticalRmsMmS:r.vertical.rms,tiltPeakDeg:r.tilt.peak,pitchRollRmsRadS:r.pitchRollRate.rms,
   gyroDeltaRmsRadS:r.gyroDelta.rms,slipMeanMmS:r.slip.mean,slipRmsMmS:r.slip.rms,
   pathMeanMm:r.path.mean,driftMeanMm:r.drift.mean,stanceMeanMs:r.stanceMs.mean,
   peakNm:max(j=>j.torque.peak),maxRmsNm:max(j=>j.torque.rms),maxOverMs:max(j=>j.overMs),
   kneePeakNm:max(j=>j.torque.peak,knees),kneeMaxRmsNm:max(j=>j.torque.rms,knees),
   kneeMaxOverMs:max(j=>j.overMs,knees),maxContinuousOverMs:max(j=>j.longestMs),
   maxRmsTorqueDeltaNm:max(j=>j.slew.rms),maxRmsAngleErrorDeg:max(j=>j.error.rms),
   peakMotorRadS:max(j=>j.velocity.peak),peakPoweredRadS:max(j=>j.powered.peak),
   clippedMs:r.clippedMs,anyOverMs:r.anyOverMs,otherGroundMs:r.otherGroundMs,airMs:r.airMs,
   ...(r.support?{supportF1:r.support.f1}:{})
 }
}
function diffs(a,b){
 return Object.fromEntries(Object.keys(a).filter(k=>k in b).map(k=>[k,+a[k].toFixed(7)-b[k]]))
}
const overview=results.map((r,i)=>{
 const now=reduce(r),old=baseline?.results[i]
 const row={name:r.name,fail:r.fail,now}
 if(old){
   row.baselineFail=old.fail
   // Avoid reporting a lower torque or slip simply because a run ended early.
   if(!r.fail&&!old.fail&&r.elapsed===old.elapsed){
     row.delta=diffs(now,reduce(old))
     row.steadyDelta=r.phases.map((p,k)=>diffs(phase(p),phase(old.phases[k])))
   }
 }
 return row
})
function phase(p){
 const {forward,lateral,yaw}=p.steady
 return {forwardMmS:forward.mean,forwardStdMmS:forward.std,lateralMmS:lateral.mean,yawDegS:yaw.mean}
}
if(baseline)console.table(overview.map(({name,delta:d})=>d?{
  name,forward:d.forwardMmS.toFixed(2),slip:d.slipMeanMmS.toFixed(2),gyro:d.gyroDeltaRmsRadS.toFixed(5),torque:d.maxRmsNm.toFixed(3),overMs:d.maxOverMs,kneeOverMs:d.kneeMaxOverMs,clipMs:d.clippedMs
}:{name,failed:true}))
const report={runtime:{node:process.version,mujoco:mj.mj_versionString()},hashes,baselineHashes:baseline?.hashes,routes,overview,results}
fs.writeFileSync(output,JSON.stringify(report,(_,v)=>typeof v==='number'?+v.toFixed(7):v,2)+'\n')
