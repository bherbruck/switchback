import load from '@mujoco/mujoco'
import {Simulation} from './simulation.mjs'
import {course} from './world.mjs'
import fs from 'node:fs'
let s=new Simulation(await load())
let data=[]
for(let type of [2,3,4])for(let seed of type===2?[427]:[427,...Array.from({length:20},(_,i)=>i+1)]){
 let {xml}=course(type,seed)
 let tag=type+'-'+seed
 fs.writeFileSync('env/'+tag+'.xml',xml)
 if(type===4&&seed!==427)continue
 s.seed=seed;s.reset(type);s.tick(950);s.action('hind');s.manual([1,0,0,0]);s.tick(525+240)
 let save=()=>[...s.d.qpos,...s.d.qvel],rec={tag,x:save(),toes:s.toes}
 data.push(rec)
 if(type===3)continue
 s.tick(960)
 rec.y=save();rec.pulse=s.hind.pulse;rec.samples=[]
 for(let i=0;i<3320;i++){
  let d=s.d,p=d.geom_xpos,g=s.hind
  if(i===1800)rec.st=[...save(),g.vel,g.err,g.prev]
  if(i>=1800&&i<=2120&&i%20===0){
   let l=3*s.toes[2],r=3*s.toes[3];console.log(i,...[(i/153.60159)%2,d.subtree_com[3]*1000,p[l]*1000,p[l+2]*1000-15,p[r]*1000,p[r+2]*1000-15,g.vel*1e3,d.xmat[16]*1e3,d.subtree_com[4]*1000].map(v=>+v.toFixed(2)))
  }
  s.step()
 }
}
fs.writeFileSync('data.json',JSON.stringify(data))
s.dispose()
