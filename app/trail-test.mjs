import assert from 'node:assert/strict'
import load from '@mujoco/mujoco'
import {Simulation} from './simulation.mjs'
import {randomRails} from './world.mjs'
const s=new Simulation(await load())
for(const scene of [3,4]){
 s.action('scene',scene)
 assert.equal(s.seed,427)
 s.action('trail');s.tick(1700)
 s.action('pause');s.tick(100)
 assert.equal(s.steps,1700)
 s.action('pause');s.tick(3200)
 assert(s.hind&&s.trail)
 s.action('input',.5,0,.4,0);s.tick(10)
 assert(!s.trail&&s.hind&&s.input[0]===.5)
 s.action('trail');s.tick(2500);s.action('trail')
 assert(!s.trail&&!s.input.some(Boolean))
 for(let j=0;j<2;j++){
  if(j)s.action('shuffle')
  assert.equal(s.scene,scene)
  if(j&&scene===4){
   assert.deepEqual(s.terrain.blocks,randomRails(s.seed))
   assert.equal(s.terrain.blocks.length,12)
   for(const [i,b] of s.terrain.blocks.entries()){
    const geom=s.M.geom('obstacle'+i)
    assert.deepEqual(Array.from(geom.size),b.size)
    assert.deepEqual(Array.from(geom.pos),b.pos)
   }
  }
  s.action('trail');s.tick(950+1725)
  let x=s.d.subtree_com[3]
  for(let k=0;k<135;k++)s.tick(100)
  let travel=s.d.subtree_com[3]-x
  s.tick(2400)
  console.log(scene,s.seed,travel.toFixed(3),s.state().stage,s.state().tilt.toFixed(2))
  if(!j)assert(!s.trail&&!s.recovery&&!s.hind&&s.state().tilt<16&&travel>1)
 }
}
s.dispose()
