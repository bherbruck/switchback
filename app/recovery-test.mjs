import assert from 'node:assert/strict'
import load from '@mujoco/mujoco'
import {Simulation} from './simulation.mjs'

const s=new Simulation(await load())
function kick(){
  const t=s.steps
  s.action('push')
  for(let i=0;i<51;i++){
    s.tick(1)
    assert.equal(s.d.xfrc_applied[7],i<50?45:0)
  }
  assert.equal(s.steps,t+51)
  s.tick(2050)
}
function recover(){
  const {M,d,steps,revision}=s,q=d.qpos.slice(),v=d.qvel.slice()
  assert(s.recovery&&!s.recovery.active)
  s.action('recover')
  assert.deepEqual(d.qpos,q)
  assert.deepEqual(d.qvel,v)
  s.tick(300)
  assert.equal(s.recovery.t,300)
  s.action('pause');s.tick(100);assert.equal(s.steps,steps+300);s.action('pause')
  // The new stock rocking sequence can take over five seconds after a kick.
  for(let i=0;i<62;i++){
    s.tick(100)
    assert.equal(s.d.xfrc_applied[7],0)
    assert(s.d.ctrl.every(x=>Math.abs(x)<=1.6))
  }
  assert(s.M===M&&s.d===d&&s.revision===revision)
  assert.equal(s.steps,steps+6500)
  assert(Math.abs(d.time-s.steps/1000)<1e-8)
  return !s.recovery&&s.state().tilt<18
}
function drive(){
  const x=s.d.site_xpos.slice(0,2)
  s.manual([1,0,0,0]);s.tick(1800)
  assert(Math.hypot(s.d.site_xpos[0]-x[0],s.d.site_xpos[1]-x[1])>.05)
}
for(const [ms,op] of [[50,'stop'],[600,'recover'],[1250,'stop'],[1500,'recover'],[2100,'stop']]){
  s.action('rollTest',1);s.tick(1800);s.action('recover');s.tick(ms)
  assert(s.recovery.active)
  if(ms===600)s.action('pause')
  const {steps,M,d}=s,q=d.qpos.slice(),v=d.qvel.slice()
  s.action(op)
  assert(!s.recovery&&s.d===d&&s.M===M&&s.steps===steps)
  assert.deepEqual(d.qpos,q);assert.deepEqual(d.qvel,v)
  if(s.paused)s.action('pause')
  s.manual([1,0,0,0]);s.tick(45)
  assert(!s.recovery&&s.request[0]===1&&s.steps===steps+45)
  console.log('Released to manual at',ms,'ms')
}
for(const side of [1,-1]){
  s.action('rollTest',side)
  s.tick(2200)
  assert(s.terrain.rig&&s.d.xmat[17]<0&&s.d.xmat[16]*side>.8)
  assert(recover());drive()
  console.log('Inverted drop, side',side,'recovered and drove')
}
for(const scene of [0,1]){
  s.reset(scene);s.tick(950);s.action('hind');s.tick(6100)
  assert(!s.terrain.rig)
  if(!s.recovery){
    assert(s.hind && s.state().stage==='Balancing')
    s.action('hind');s.tick(2500)
    assert(!s.hind&&!s.recovery&&s.state().tilt<16)
    drive()
    console.log('Stock robot balanced and landed on course',scene)
    continue
  }
  assert(recover());drive()
  console.log('Stock robot recovered after failed hop on course',scene)
}
for(const hind of [false,true]){
  s.reset(2,0,true);s.tick(950)
  if(hind){s.action('hind');s.tick(4000);assert.equal(s.state().stage,'Balancing')}
  kick()
  assert(recover());drive()
  console.log('Kick with hoops,',hind?'two legs':'four legs','recovered and drove')
}
s.action('reset');assert(!s.terrain.rig)
s.tick(950);kick()
if(s.recovery){
  const ok=recover()
  if(!ok)assert.equal(s.state().stage,'Try again')
  console.log('Stock robot after kick',s.state().stage,'tilt',s.state().tilt.toFixed(1))
}
s.dispose()
