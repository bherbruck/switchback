// Exact upside-down fixture. Keep gravity and the servos running throughout settling.
import load from '@mujoco/mujoco'
import assert from 'node:assert/strict'
import {Simulation} from './simulation.mjs'
const s=new Simulation(await load())
for(const ms of [1800,2500,3600]){
 s.action('bellyTest')
 assert(!s.terrain.rig && s.M.nbody===18)
 const d=s.d
 assert.deepEqual(Array.from(d.qpos.subarray(3,7)),[0,1,0,0])
 s.tick(ms)
 assert(s.state().tilt>175)
 const q=d.qpos.slice(),v=d.qvel.slice()
 s.action('recover')
 assert.deepEqual(d.qpos,q);assert.deepEqual(d.qvel,v)
 let low=s.state().tilt
 for(let i=0;i<600;i++){s.tick(10);low=Math.min(low,s.state().tilt)}
 assert(s.d===d&&s.steps===ms+6000)
 assert(!s.recovery && s.state().tilt<10, 'did not recover from settled stock drop')
 console.log(ms,'ms settling, tilt min',low.toFixed(1),'end',s.state().tilt.toFixed(1),s.state().stage)
}
s.dispose()
