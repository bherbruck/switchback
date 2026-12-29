import {clip} from './world.mjs'
export const joint=[7,8,9,11,12,13,15,16,17,19,20,21]

export function servoStep(sim,u){
  const {d,mj,M}=sim
  const q=d.qpos,v=d.qvel,ctrl=d.ctrl
  let clipped=false
  for(let k=0;k<12;k++){
    const i=joint[k],rate=v[i-1],tr=30*(u[k]-q[i])-.5*rate
    const b=tr*rate>0?clip(2.94*(1-Math.abs(rate)/4.712389),0,1.6):1.6
    ctrl[k]=clip(tr,-b,b)
    if(Math.abs(ctrl[k]-tr)>.000001)clipped=true
  }
  if(clipped)sim.clipped++
  mj.mj_step(M,d)
  sim.steps++
}
