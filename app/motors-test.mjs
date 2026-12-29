// Run with node motors-test.mjs. No browser, fixtures or output files.
import assert from 'node:assert/strict'
import load from '@mujoco/mujoco'
import {Simulation} from './simulation.mjs'

const mj=await load()
const s=new Simulation(mj)
const state=()=>s.state(), act=(...args)=>s.action(...args)
const within=(v,a,b)=>assert.ok(v>=a&&v<=b,`${v} outside [${a}, ${b}]`)
function fresh(){
  const m=state().motors
  assert.equal(state().t,0)
  assert.equal(s.M.nq,31)
  assert.equal(s.nominal.nq,19)
  assert.equal(s.M.ntendon,12)
  assert.deepEqual(s.d.qpos.slice(7,19),s.d.qpos.slice(19))
  within(m.voltage,10.5,12.5)
  within(m.latency,1,6)
  within(m.period,5,13)
  within(m.gap,.03,.5)
  assert.deepEqual([m.load,m.peak,m.rms],[m.voltage,0,0])
  return {...m}
}
try{
  assert.equal(state().motors,null)
  const rev=s.revision
  act('resample')
  assert.equal(s.revision,rev)
  act('motors')
  const first=fresh()
  assert.equal(first.seed,427)

  // Observe the actual 12 controls passed to MuJoCo, excluding planner previews.
  // Independently check lifetime peak and the rolling RMS after one full window.
  const trace=[]
  const watched=Object.create(mj)
  watched.mj_step=(model,d)=>{
    if(d===s.d)trace.push(d.ctrl.slice())
    mj.mj_step(model,d)
  }
  s.mj=watched
  act('reset')
  assert.deepEqual(fresh(),first)
  act('input',1,0,.5,0)
  s.tick(1350)
  assert.equal(trace.length,1350*s.substeps)
  const peak=trace.reduce((p,u)=>Math.max(p,...u.map(Math.abs)),0)
  const window=trace.slice(-1000*s.substeps)
  const rms=Math.max(...Array.from({length:12},(_,j)=>Math.sqrt(window.reduce((v,u)=>v+u[j]**2,0)/window.length)))
  within(peak,.01,1.6)
  assert.equal(state().motors.peak,peak)
  within(Math.abs(state().motors.rms-rms),0,1e-9)
  within(state().motors.load,first.voltage-.52,first.voltage)
  s.mj=mj

  act('scene',3)
  act('shuffle')
  act('rig')
  const terrain=state().seed
  assert.deepEqual(fresh(),first)
  act('resample')
  const next=fresh()
  assert.notEqual(next.seed,first.seed)
  assert.notEqual(next.voltage,first.voltage)
  assert.deepEqual([state().scene,state().seed,state().rig],[3,terrain,true])
  act('demo');s.tick(100);act('stop')
  assert.equal(state().demo,false)
  act('scene',2);act('hind');s.tick(60)
  assert.ok(state().upright && state().motors.peak>0)
  act('hind')
  assert.equal(state().want,false)
  for(const [drop,cancel] of [['bellyTest','recover'],['rollTest','stop']]){
    act(drop);s.tick(600)
    assert.ok(state().fallen && state().motors.seed===next.seed)
    act('recover');s.tick(240)
    assert.ok(state().recovering)
    const q=s.d.qpos.slice(), t=state().t
    act(cancel)
    assert.deepEqual(s.d.qpos,q)
    assert.deepEqual([state().t,state().recovering,state().motors.seed],[t,false,next.seed])
    s.tick(25)
    within(state().motors.peak,.01,1.6)
    assert.ok(s.matrices().every(Number.isFinite))
  }
  act('motors')
  assert.deepEqual([state().motors,state().rig,state().t,s.M.nq],[null,true,0,19])
  s.tick(25)
  act('motors')
  assert.deepEqual(fresh(),first)
  console.log('PASS servo variation, reset, limits, mode changes and cancellation',{peak,rms,seeds:[first.seed,next.seed]})
}finally{s.dispose()}
