// Copy into an app directory and run node stand-check.mjs 0 427 ... > results.jsonl
// One JSON row per trial. Seed 0 is the nominal model. No controller state is written.
import load from '@mujoco/mujoco'
import {Simulation} from './simulation.mjs'
import assert from 'node:assert/strict'

const mj=await load()
const rad=180/Math.PI, round=v=>Math.round(v*1000)/1000
const seeds=process.argv.slice(2).map(Number)
if(!seeds.length)seeds.push(0,427)
for(const motorSeed of seeds){
  for(const drive of [false,true]){
    const sim=new Simulation(mj,2,427,{motorSeed})
    try{ console.log(JSON.stringify(trial(sim,drive,motorSeed))) }
    finally{sim.dispose()}
  }
}

function trial(s,drive,seed){
  const {d,M,revision}=s
  const out={seed,drive,profile:{...s.state().motors},phases:{},loss:null,fall:null,firstStrike:null,flightMs:0}
  const xy=()=>[d.subtree_com[3],d.subtree_com[4]]
  let stage,x,y,yaw,at,clip,air=0
  const heading=()=>Math.atan2(-d.xmat[10],d.xmat[13])
  function enter(name){
    if(stage){
      const r=out.phases[stage], [a,b]=xy()
      r.ms=s.steps-at
      r.dx=round(1000*((a-x)*Math.cos(yaw)+(b-y)*Math.sin(yaw)))
      r.dy=round(1000*((b-y)*Math.cos(yaw)-(a-x)*Math.sin(yaw)))
      r.yaw=round(Math.atan2(Math.sin(heading()-yaw),Math.cos(heading()-yaw))*rad)
      r.clip=s.clipped-clip
    }
    if(!name)return
    stage=name;at=s.steps;[x,y]=xy();yaw=heading();clip=s.clipped
    out.phases[name]={begin:at-1250,peakPitchErr:0,peakDrift:0,nonFootMs:0}
  }
  const event=()=>({stage,ms:s.steps-1250,phaseMs:s.steps-at,pitch:round(Math.atan2(d.xmat[15],d.xmat[17])*rad),height:round(d.subtree_com[5]*1000)})
  function loss(reason){out.loss??={...event(),reason}}
  function step(){
    s.tick(1)
    assert(s.revision===revision&&d===s.d&&Math.abs(d.time-.001*s.steps)<1e-6&&Number.isFinite(d.qpos[2]))
    const r=out.phases[stage], [a,b]=xy()
    r.peakDrift=Math.max(r.peakDrift,round(1000*Math.hypot(a-x,b-y)))
    if(d.ncon){
      const list=d.contact
      try{
        for(let i=0;i<d.ncon;i++){
          const c=list.get(i),[g,h]=c.geom
          c.delete()
          const floor=M.geom_bodyid[g]===0?h:M.geom_bodyid[h]===0?g:-1
          if(floor>=0&&!s.toes.includes(floor)){
            r.nonFootMs++
            out.firstStrike??={...event(),geom:floor}
            break
          }
        }
      }finally{list.delete()}
    }
    if(stage==='rise'){
      air=d.ncon?0:air+1
      out.flightMs=Math.max(air,out.flightMs)
    }
    if(['catch','hold','walk','stop','setDown'].includes(stage)&&!s.hind?.desc){
      const err=Math.abs(Math.atan2(d.xmat[15],d.xmat[17])-1.098)
      r.peakPitchErr=Math.max(r.peakPitchErr,round(err*rad))
      if(err>.43||d.subtree_com[5]<.16)loss('outside biped envelope')
    }
    if(s.recovery){
      loss('fallen')
      out.fall=event()
    }
  }
  function run(name,n,until=()=>false){
    enter(name)
    for(let i=0;i<n&&!out.fall&&!until();i++)step()
  }
  s.action('input',+drive,0,0,0)
  run('approach',1250)
  if(!out.fall){
    s.action('hind')
    run('rise',3400,()=>s.hind?.count>=1200)
    if(!out.fall){
      out.rise=event()
      if(s.hind?.count<1200)loss('launch timeout')
      run('catch',700)
    }
  }
  if(!out.fall)run(drive?'walk':'hold',3000)
  if(!out.fall){
    s.action('input',0,0,0,0)
    run('stop',1600)
  }
  if(!out.fall){
    s.action('hind')
    run('setDown',1700,()=>s.hind?.desc||!s.hind)
    if(!out.fall&&s.hind)run('landing',1400,()=>!s.hind)
    if(!out.fall&&s.hind)loss('landing timeout')
    if(!out.fall){
      out.touchdown=event()
      run('settle',1000)
      out.finalTilt=round(s.state().tilt)
      if(out.finalTilt>10||s.hind)loss('failed to settle')
    }
  }
  enter(null)
  out.peak=s.state().motors?.peak
  out.pass=!out.loss&&!out.firstStrike
  return out
}
