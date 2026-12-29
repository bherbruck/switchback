import load from '@mujoco/mujoco'
import fs from 'node:fs'
import {Simulation} from './simulation.mjs'
const s=new Simulation(await load()), data=[]
for(const side of [1,-1]){
 s.action('rollTest',side);s.tick(2200);s.action('recover');s.tick(1050);
 console.log('rolling',side,s.state().tilt,s.state().stage)
 data.push([...s.d.qpos,...s.d.qvel])
}
s.dispose()
fs.writeFileSync('inverted.json',JSON.stringify(data))
