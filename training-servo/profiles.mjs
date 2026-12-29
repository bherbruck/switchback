import load from '@mujoco/mujoco'
import {Simulation} from './simulation.mjs'
import assert from 'node:assert/strict'
const mj=await load(),s=new Simulation(mj)
for(const seed of (process.argv.length>2?process.argv.slice(2).map(Number):[0,427,73645,19427,15141,32715,91450])){
 s.motorSeed=seed
 for(const task of ['gate','roll','hop','hoop']){
  s.reset(task==='gate'?5:2)
  if(task==='roll')s.action('bellyTest')
  if(task==='hoop')s.action('rollTest',1)
  const d=s.d
  let launched=false,travel=0,hits=0,peak=0
  if(task==='gate'){
   s.action('demo')
   const blocks=[0,1,2].map(i=>{
    const g=s.M.geom('obstacle'+i),id=g.id;g.delete();return id
   })
   while(s.demo&&!s.edge){
    s.step()
    const a=s.d.contact
    for(let k=0;k<s.d.ncon;k++){
     const c=a.get(k)
     if(blocks.some(g=>c.geom.includes(g)))hits++
     c.delete()
    }
    a.delete()
    peak=Math.max(peak,s.drives?.state.rms||0)
   }
   travel=s.d.subtree_com[3]
   assert(!s.edge&&!s.recovery&&hits===0&&travel>2)
  }else if(task==='hop'){
   s.tick(950);s.action('hind');s.manual([1,0,0,0])
   s.tick(1725);launched=s.hind&&Math.abs(s.hind.pitch-1.098)<.13
   const x=d.subtree_com[3]
   s.tick(1875);s.manual([0,0,0,0]);s.tick(400)
   travel=d.subtree_com[3]-x
   if(s.hind)s.action('hind')
   s.tick(2200)
  }else{
   s.tick(1800);s.action('recover');s.tick(6000)
  }
  const ok=!s.recovery&&!s.hind&&s.d.xmat[17]>.90&&(task!=='hop'||Boolean(launched&&travel>.09))
  console.log(JSON.stringify({task,seed,ok,hits,travel,peak,elapsed:s.steps}))
  if(!seed)assert(ok)
 }
}
s.dispose()
