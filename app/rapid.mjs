import {Simulation} from './simulation.mjs'
import load from '@mujoco/mujoco'
const s=new Simulation(await load())
for(let start of [0,100,1250,2750,3300]){
 s.reset(2)
 const d=s.d
 s.manual([1,0,1,0])
 s.action('hind')
 s.tick(start);s.action('hind');s.tick(77);s.action('hind')
 s.tick(4200)
 console.log('Up',start,s.steps,s.state().stage,s.state().tilt.toFixed(2))
 if(s.d!==d||!s.hind||Math.abs(s.hind.pitch-1.098)>.13)throw Error('failed to rise')
 s.action('hind');s.tick(2300)
 if(s.d!==d||s.hind||s.state().tilt>10||s.steps!==start+6577)throw Error('failed to land')
 console.log('Down',s.steps,s.state().tilt.toFixed(2))
}
s.reset(0)
s.tick(204);s.action('hind');if(s.scene!==0||s.hind||s.steps!==204)throw Error('unexpected terrain change')
s.dispose()
