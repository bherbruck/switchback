import load from '@mujoco/mujoco'
import {Simulation} from './simulation.mjs'
import assert from 'node:assert/strict'
const mj=await load(),s=new Simulation(mj)
for(const scene of [0,1,2,3,4,5]){
 s.reset(scene);s.action('bellyTest')
 assert(s.scene===scene&&!s.terrain.rig&&!s.d.ncon)
 s.tick(1800);s.action('recover')
 let ms=0,last='',timeline=[]
 for(;ms<12500&&s.recovery?.active;ms++){
  s.step()
  if(last!==s.recovery?.stage){last=s.recovery?.stage;timeline.push([ms,last,s.recovery?.choice])}
 }
 assert(!s.recovery&&s.d.xmat[17]>.89)
 console.log(scene,!s.recovery,ms,s.state().tilt,JSON.stringify(timeline))
}
for(const [scene,ms,stop] of [[3,100,'recover'],[4,1470,'stop'],[5,2450,'recover'],[5,5550,'stop']]){
 s.reset(scene)
 if(scene!==5)s.action('shuffle')
 const seed=s.seed
 s.action('bellyTest')
 assert(s.seed===seed&&s.scene===scene)
 s.tick(1800)
 s.action('recover')
 s.tick(ms)
 assert(s.recovery?.active)
 if(ms===5550)assert(s.recovery.retry)
 const {d,steps}=s,q=d.qpos.slice(),v=d.qvel.slice()
 s.action('pause')
 s.tick(50)
 s.action(stop)
 assert(!s.recovery&&s.steps===steps&&s.d===d)
 assert.deepEqual(d.qpos,q)
 assert.deepEqual(d.qvel,v)
 s.action('pause')
 s.manual([.6,0,0,0])
 s.tick(10)
 assert(!s.recovery&&s.steps===steps+10&&s.request[0]===.6)
 console.log('Cancelled',scene,ms,seed)
}
s.dispose()
