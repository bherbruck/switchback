// Bare-body recovery audit. Run beside simulation.mjs with Node 22.18+.
// Each counter increments at most once per 1 ms step, regardless of contact multiplicity.
import load from '@mujoco/mujoco'
import {Simulation} from './simulation.mjs'
import fs from 'node:fs'
import assert from 'node:assert/strict'
const mj=await load()
const msDelays=[1800,900,1350,2200,2600,3500]
const records=[]
const rnd=x=>Math.round(x*1e5)/1e5
function stat(){return {contactMs:0,episodes:0,gt1ms:0,gt2ms:0,gt5ms:0,gt5Intervals:[],peakMm:0,peakAtMs:0}}
function add(row,depth,t) {
  if(depth<=0)return
  if(row.last!==t-1)row.episodes++
  row.last=t
  row.contactMs++
  if(depth>1)row.gt1ms++
  if(depth>2)row.gt2ms++
  if(depth>5){
    row.gt5ms++
    const prev=row.gt5Intervals.at(-1)
    if(!prev||prev[1]+1!==t)row.gt5Intervals.push([t,t])
    else prev[1]=t
  }
  if(depth>row.peakMm){row.peakMm=depth;row.peakAtMs=t}
}
const atLeastOne=(a,v)=>a.some(x=>Math.abs(x)>=v)
for(const settleMs of msDelays){
  const s=new Simulation(mj)
  s.action('bellyTest')
  const {M,d,revision}=s
  assert(!s.terrain.rig&&M.nu===12&&M.nv===18)
  assert.deepEqual([...d.qpos.slice(0,7)],[0,0,.377,0,1,0,0])
  assert.equal(M.opt.timestep,.001)
  s.tick(settleMs)
  const q0=d.qpos.slice(),v0=d.qvel.slice()
  const result={settleMs,kg:M.body_mass.reduce((a,b)=>a+b),startTilt:s.state().tilt,
    startSpin:Math.hypot(...v0.slice(3,6)),manualMs:null,clipMs:0,atCapMs:0,clipBelowCapMs:0,
    nonGroundContactMs:0,applied:0,peakNm:0,peakSpeed:0,peakMotoringSpeed:0,
    jointLimitOvershootDeg:0,ground:stat(),geoms:{}}
  const names=Array.from({length:M.ngeom},(_,i)=>{const g=M.geom(i),name=g.name;g.delete();return name})
  s.action('recover');assert.deepEqual(d.qpos,q0);assert.deepEqual(d.qvel,v0)
  for(let t=1;t<=6000;t++){
    const rate=d.qvel.slice(6),clipped=s.clipped
    s.tick(1)
    assert(d===s.d&&M===s.M&&revision===s.revision)
    result.applied=Math.max(result.applied,...d.xfrc_applied.map(Math.abs),...d.qfrc_applied.map(Math.abs))
    if(!s.recovery&&result.manualMs===null)result.manualMs=t
    const cap=atLeastOne(d.actuator_force,1.6-1e-6)
    if(cap)result.atCapMs++
    if(s.clipped>clipped){
      result.clipMs++
      if(!cap)result.clipBelowCapMs++
    }
    for(let k=0;k<12;k++){
      const v=rate[k],a=d.actuator_force[k],q=d.qpos[k+7]
      result.peakNm=Math.max(result.peakNm,Math.abs(a))
      result.peakSpeed=Math.max(result.peakSpeed,Math.abs(v))
      if(v*a>0)result.peakMotoringSpeed=Math.max(result.peakMotoringSpeed,Math.abs(v))
      const over=Math.max(M.jnt_range[2*k+2]-q,q-M.jnt_range[2*k+3])*180/Math.PI
      if(over>result.jointLimitOvershootDeg){
        result.jointLimitOvershootDeg=over;result.jointLimitTimeMs=t;result.jointLimitMotor=k
      }
    }
    if(d.ncon){
      let objects={},other=false,peak=0
      const list=d.contact
      for(let i=0;i<d.ncon;i++){
        const ct=list.get(i),[a,b]=ct.geom,mm=-1000*ct.dist
        ct.delete()
        const name=names[a]==='ground'?names[b]:names[b]==='ground'?names[a]:null
        if(name===null){other=true;continue}
        objects[name]=Math.max(mm,objects[name]||0);peak=Math.max(peak,mm)
      }
      list.delete()
      if(other)result.nonGroundContactMs++
      add(result.ground,peak,t)
      for(const [name,depth] of Object.entries(objects))add(result.geoms[name]??=stat(),depth,t)
    }
    if(t===result.manualMs){
      result.untilManual={atCapMs:result.atCapMs,clipMs:result.clipMs,clipBelowCapMs:result.clipBelowCapMs,
        ground:{...result.ground},geoms:structuredClone(result.geoms)}
    }
  }
  assert(result.applied===0&&result.peakNm<=1.600001)
  result.tiltEnd=s.state().tilt;result.footContact=s.footContacts()
  const start=d.subtree_com.slice(3,5)
  s.manual([1,0,0,0]);s.tick(1800)
  result.driveMm=1000*Math.hypot(d.subtree_com[3]-start[0],d.subtree_com[4]-start[1])
  records.push(result)
  console.log(settleMs,result.manualMs,result.atCapMs,result.clipMs,result.clipBelowCapMs,rnd(result.ground.peakMm),rnd(result.driveMm))
  s.dispose()
}
fs.writeFileSync('recovery-audit.json',JSON.stringify(records,null,2))
assert(records.every(r=>r.manualMs&&r.footContact.every(Boolean)&&r.tiltEnd<3&&r.driveMm>100&&r.nonGroundContactMs===0))
