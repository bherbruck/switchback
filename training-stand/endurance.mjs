import {Simulation} from './simulation.mjs'
import load from '@mujoco/mujoco'
const mj=await load()
for(const seed of process.argv.slice(2).map(Number)){
 const s=new Simulation(mj,2,427,{motorSeed:seed})
 s.tick(1250);s.action('hind');s.tick(1725)
 let peak=0,n=0
 const c=s.d.subtree_com,x=c[3],y=c[4]
 for(;n<10000&&!s.recovery;n+=10){
  s.tick(10)
  if(n>1000)peak=Math.max(peak,s.drives.state.rms)
 }
 const drift=1000*Math.hypot(c[3]-x,c[4]-y)
 if(s.hind){s.action('hind');s.tick(2400)}
 console.log(JSON.stringify({seed,heldMs:n,peak,drift,ok:n===10000&&!s.recovery&&!s.hind&&s.d.xmat[17]>.90}))
 s.dispose()
}
