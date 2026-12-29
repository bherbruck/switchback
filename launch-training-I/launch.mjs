import load from '@mujoco/mujoco'
import {Simulation} from './simulation.mjs'
const s=new Simulation(await load())
for(let rig of (process.argv[2]===undefined?[false,true]:[!!Number(process.argv[2])])){
 for(let i of [0,1,2,3,4,5]){
 s.reset(2,0,rig)
 const u=[[0,0,0,0],[1,0,0,0],[1,0,1,0],[0,1,0,0],[0,0,1,0],[1,0,0,0]][i]
 const t=[950,950,1800,0,950,1250][i]
 if(i===2||i===5)s.manual(u)
 s.tick(t);s.action('hind')
 if(i!==5)s.manual(u)
 s.tick(1725)
 let start=s.state().tilt.toFixed(2),pulse=s.hind?.pulse,peak=0
 for(let j=0;j<80;j++){
 s.tick(50)
 peak=Math.max(peak,Math.abs(s.state().tilt-63))
 }
 const state=s.state()
 s.manual([0,0,0,0]);s.action('hind');s.tick(2450)
 console.log(rig,t,u.slice(0,3).join(''),pulse,start,state.stage,state.tilt.toFixed(2),peak.toFixed(2),state.travel.toFixed(3),s.state().stage,s.state().tilt.toFixed(1))
 }
}
s.dispose()
