import {Simulation} from './simulation.mjs'

import load from '@mujoco/mujoco'
import fs from 'node:fs'
const mj=await load()
for(const [name,S,rig] of [['after',Simulation,false],['rig',Simulation,true]]){
 let s=new S(mj)
 s.reset(2,0,rig);s.tick(950);s.action('hind');s.tick(525)
 let obs=()=>[...s.d.qpos,...s.d.qvel]
 fs.writeFileSync(name+'.json',JSON.stringify(obs()))
 fs.writeFileSync(name+".xml",JSON.parse(fs.readFileSync("worlds.json"))[2].xml)
 if(name==='rig')fs.writeFileSync('rig.xml',JSON.parse(fs.readFileSync('worlds.json'))[2].xml.replace('<geom name="hull"', '<body name="RollHoops">'+JSON.parse(fs.readFileSync('hoops.json')).map(x=>'<geom type="capsule" fromto="'+x.join(' ')+'" size=".004" density="1150"/>').join('')+'</body><geom name="hull"'))
 s.dispose()
}
