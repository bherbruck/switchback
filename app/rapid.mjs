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
for(const scene of [0,1,2,3,4,5,3]){
 if(scene===3)s.action('shuffle')
 else s.reset(scene)
 const {M,d,terrain}=s
 s.tick(900)
 const q=d.qpos.slice()
 s.action('hind')
 if(!s.hind||s.steps!==900||!q.every((x,i)=>x===d.qpos[i]))throw Error('unexpected pose change')
 s.manual([1,0,0,0])
 for(let i=0;i<50;i++){
  s.tick(100)
  const st=s.state()
  if(!Number.isFinite(st.tilt+st.speed+st.height)||st.contact.length!==4)throw Error('invalid telemetry')
 }
 if(s.scene!==scene||s.M!==M||s.d!==d||s.terrain!==terrain||s.steps!==5900||(!s.hind&&!s.recovery))throw Error('scene changed during hop')
 console.log('Course',scene,s.state().stage,'tilt',s.state().tilt.toFixed(1),'deg',s.state().travel.toFixed(2),'m')
}
s.dispose()
