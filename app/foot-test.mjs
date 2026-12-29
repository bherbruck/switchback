// MuJoCo state layout and control regression checks for the fixed-foot S8.
import load from '@mujoco/mujoco'
import assert from 'node:assert/strict'
import {Simulation} from './simulation.mjs'
import {joint} from './servo.mjs'
const mj=await load(),s=new Simulation(mj)
const weight=1.5889430729970326
for(const rig of [false,true]){
 for(let scene=0;scene<6;scene++){
  s.reset(scene,0,rig)
  const {M,d}=s
  assert.equal(M.nq,19);assert.equal(M.nv,18);assert.equal(M.nu,12)
  assert.equal(M.nbody,rig?19:18)
  const mass=M.body_mass.reduce((a,b)=>a+b)
  assert(Math.abs(mass-weight-(rig?.0392:0))<(rig?.0001:1e-8))
  for(let i=0;i<12;i++){
   const j=M.actuator_trnid[2*i]
   assert.equal(M.jnt_qposadr[j],joint[i])
   assert.equal(M.jnt_dofadr[j],joint[i]-1)
  }
  assert.equal(new Set(s.toes).size,4)
  for(let i=0;i<4;i++){
   assert.equal(M.geom_bodyid[s.toes[i]],5+4*i)
   assert.equal(M.geom_size[3*s.toes[i]],.015)
   assert.equal(M.body_jntnum[5+4*i],0)
  }
  if(scene===2)assert(Math.abs(d.qpos[2]-s.p.initial[2]-.00262)<1e-12)
  s.tick(900);s.manual([1,0,0,0]);s.tick(1300)
  assert.equal(s.steps,2200)
  assert(s.matrices().every(Number.isFinite)&&d.qvel.every(Number.isFinite))
  assert(d.ctrl.every(x=>Math.abs(x)<=1.6)&&s.state().contact.every(Number.isFinite))
  assert(!s.recovery, 'unexpected fall')
  assert(s.state().speed>5)
  console.log(scene,rig?'hoops':'stock',mass.toFixed(5),s.state().height.toFixed(1),s.state().speed.toFixed(1))
 }
}
s.action('shuffle');s.tick(400)
assert(s.terrain.seed!==427&&s.scene===3&&s.terrain.side===121)
s.action('reset');assert(!s.terrain.rig)
s.dispose()
