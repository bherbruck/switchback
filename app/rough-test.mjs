import load from '@mujoco/mujoco'
import {Simulation} from './simulation.mjs'
import fs from 'node:fs'
const mj=await load(), s=new Simulation(mj)
const idle=[0,0,0,0],fwd=[1,0,0,0]
const group=process.argv[2]||'holdout',scene=Number(process.argv[3]),n=Number(process.argv[4]||10)
const result=[]
let seeds=Array.from({length:n},(_,i)=>group==='original'?427:group==='fresh'?51193+i*1853:27101+i*703)
for (const [i,seed] of seeds.entries()){
 s.seed=seed;s.reset(scene)
 if(scene===4&&s.terrain.blocks.length!==(seed===427?6:12))throw Error("Wrong rail count")
 let delay=group==='original'?950:[0,950,2500,600,1700][i%5]
 if(group==='moving')s.manual(fwd)
 s.tick(delay);s.action('hind');s.manual(['mixed','slow'].includes(group)?idle:fwd)
 s.tick(1725)
 let g=s.hind,d=s.d,x0=d.subtree_com[3],pulse=g?.pulse
 let t=0,peak=0,dev=0,bad=0,peakYaw=0,end=['mixed','slow'].includes(group)?11000:13500
 for(;t<end&&s.hind;t++){
  if(['mixed','slow'].includes(group)){
   if(t===1800)s.manual(fwd)
   if(t===4500)s.manual([1,0,.5,0])
   if(t===6000)s.manual([1,0,-.5,0])
   if(t===7500)s.manual(idle)
  }
  s.step()
  peak=Math.max(peak,Math.abs(g.pitch-1.098)*57.296)
  dev=Math.max(dev,Math.abs(d.subtree_com[4]))
  peakYaw=Math.max(peakYaw,Math.abs(g.heading)*57.296)
  for(let j=0;j<d.ncon;j++){
   const list=d.contact,contact=list.get(j),{geom1,geom2}=contact
   contact.delete();list.delete()
   if(!s.toes.slice(2).includes(geom1)&&!s.toes.slice(2).includes(geom2))bad++
  }
 }
 const x=d.subtree_com[3],y=d.subtree_com[4],dx=x-x0
 const tail=Math.min(...s.toes.slice(2).map(id=>d.geom_xpos[id*3]))
 let cleared=scene===4?tail>Math.max(...s.terrain.blocks.map(b=>b.pos[0]+b.size[0])):dx>1.0
 let ok=!!s.hind&&!s.hind.lost&&t===end,land=false
 if(ok){s.manual(idle);s.action('hind');s.tick(2400);land=!s.recovery&&!s.hind&&s.state().tilt<16}
 result.push({scene,seed,delay,pulse,t,dx,x,y,peak,dev,peakYaw,bad,cleared,ok,land})
 console.log(seed,pulse,t,dx.toFixed(3),y.toFixed(3),peak.toFixed(1),peakYaw.toFixed(1),bad,cleared,ok,land)
 fs.writeFileSync(group+scene+'.json',JSON.stringify(result,null,1))
}
s.dispose()
