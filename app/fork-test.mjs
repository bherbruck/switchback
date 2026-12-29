import load from '@mujoco/mujoco'
import {Simulation} from './simulation.mjs'
import assert from 'node:assert/strict'
const mj=await load()
for(const seed of [427,2001,73645]){
 const sim=new Simulation(mj,2,427,{motorSeed:seed})
 sim.action('input',1,0,.5,0)
 sim.tick(1001)
 const {M,d}=sim,virtual=new mj.MjData(M)
 const copy=sim.drives.fork(virtual)
 const q0=d.qpos.slice(),v0=d.qvel.slice(),record=JSON.stringify(sim.drives.state)
 const sequence=Array.from({length:320},(_,i)=>Float64Array.from(sim.target,(x,j)=>x+.1*Math.sin(i*.03+j*.1)))
 for(const u of sequence)copy.step(u)
 assert.deepEqual(q0,d.qpos);assert.deepEqual(v0,d.qvel)
 assert.equal(JSON.stringify(sim.drives.state),record)
 for(const u of sequence)sim.drives.step(u)
 assert.deepEqual(virtual.qpos,d.qpos);assert.deepEqual(virtual.qvel,d.qvel)
 assert.deepEqual(virtual.ctrl,d.ctrl);assert.deepEqual(copy.state,sim.drives.state)
 assert.deepEqual(copy.stats(),sim.drives.stats())
 virtual.delete()
 sim.action('reset')
 sim.action('hind')
 sim.tick(825)
 assert.ok(sim.hind.searchDone)
 const g=sim.hind
 const expected=g.forecastPitch
 sim.tick(900)
 assert.equal(g.pitch,expected)
 sim.action('reset')
 assert.ok(sim.launchData==null)
 sim.dispose()
 console.log(seed,'fork replay exactly matched, handoff radians',expected)
}
