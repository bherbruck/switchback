import {Simulation} from './simulation.mjs'
import load from '@mujoco/mujoco'
const mj=await load()
for(const seed of process.argv.slice(2).map(Number)){
 const s=new Simulation(mj,2,427,{motorSeed:seed})
 s.action('trail')
 let h,peak=0
 const out={seed,start:[],elapsed:0}
 const t=performance.now()
 for(let i=0;i<10100;i+=10){
   s.tick(10)
   if(s.hind)h=s.hind
   if(s.steps%500===0&&s.steps>=2500)out.start.push(Math.round((h?.pitch||0)*57.296))
   if(s.steps>3000&&s.drives)peak=Math.max(peak,s.drives.state.rms)
   if(s.recovery)break
 }
 console.log(JSON.stringify({...out,elapsed:s.steps,ok:!s.recovery&&!s.hind&&s.d.xmat[17]>.9,travel:h?.travel,peak,best:h?.best,feedback:!!h?.feedback,wall:Math.round(performance.now()-t)}))
 s.dispose()
}
