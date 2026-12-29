import {Simulation} from './simulation.mjs'
import {Hind} from './training-hind.mjs'
import {world} from './world.mjs'
import {createDrives, sample} from './motors.mjs'
import load from '@mujoco/mujoco'
import {isMainThread,parentPort,Worker} from 'node:worker_threads'
import readline from 'node:readline'
const trains=[427,60606,8003,99175,3842,14929,631,71256,67440,33333,92134,41936,26622,46425,65000,4109]
const tests=[114,48000,90001,16156,12032,82535,56261,63133,8476,25205,17234,88542,34291,32007,6241,6899,9919,54271,65893,1111,2222,3333,4444,5555]
const cmds=[[1,0,0,0],[0,0,0,0],[1,0,.5,0],[0,0,-1,0],[-1,0,0,0],[0,.5,0,0]]
if(!isMainThread){
 const mj=await load(),s=new Simulation(mj)
 s.tick(950);s.action('hind');s.manual([1,0,0,0]);s.tick(1725)
 const q=s.d.qpos.slice(),v=s.d.qvel.slice()
 const cache=new Map()
 const zero=new Float64Array(32)
 function run({seed,cmd=0,T=1800,dv=0,tilt=0,coef=null,sub=4,brake=false,land=false,log=false}){
   const profile=sample(seed)
   const id=seed*10+sub
   if(!cache.has(id)){
     const w=world(mj,2,427,false,profile,sub)
     w.nominal.delete()
     cache.set(id,{M:w.M,d:w.d,toes:s.toes,mj,scene:2,terrain:w.terrain,target:s.target})
   }
   const sim=cache.get(id),{M,d}=sim
   mj.mj_resetData(M,d)
   d.qpos.set(q);d.qvel.set(v);d.qvel.set(v.slice(6),18);d.qvel[0]+=dv;d.qvel[4]+=tilt
   sim.drives=createDrives(sim,profile,sub)
   mj.mj_forward(M,d)
   sim.clipped=0;sim.steps=1725;sim.input=cmds[cmd];sim.w=coef||zero
   const g=new Hind(sim)
   g.count=1200;g.plant=525;g.x0=d.subtree_com[3];g.y0=d.subtree_com[4];g.u.set(s.hind.u)
   let score=0,pitch=0,roll=0,top=0,power=0,limit=0,dt=0,startX=g.x0,yaw0=g.heading
   let lost=false
   for(let i=0;i<T;i++){
     if(brake&&i===T-800)sim.input=cmds[1]
     g.step(sim)
     if(i%10!==9)continue
     const a=Math.abs(g.pitch-1.09783),b=Math.abs(d.xmat[16])
     dt=i+1
     pitch+=a*a;roll+=b*b
     top=Math.max(a,top)
     if(a>.36||b>.38||g.z<.17){lost=true;break}
     score+=Math.log1p((a/.036)**2+(b/.043)**2)+.015*(d.qvel[4]**2+d.qvel[3]**2)
     power=Math.max(power,sim.drives.state.rms)
   }
   const dx=(d.subtree_com[3]-startX),dy=d.subtree_com[4]-g.y0,yaw=g.heading-yaw0
   const vx=(dx-.027)/Math.max(.1,dt*.001-(brake?.8:0))
   const goal=[.114,0,.095,.0,-.047,0][cmd]
   let cost=score*10/T+(lost?4+16*(T-dt)/T:0)+.02*sim.clipped/T+.35*Math.log1p(((vx-goal)/.05)**2)+.12*Math.log1p(((yaw/dt*1000-[0,0,.23,-.50,0,0][cmd])/.20)**2)
   let landed=null
   if(land&&!lost){
     g.want=false;sim.input=cmds[1]
     for(let i=0;i<1800&&!g.done;i++)g.step(sim)
     landed=!!g.done&&d.xmat[17]>.93
   }
   return {seed,cmd,dv,tilt,T,dt,cost,ok:!lost,landed,dx,dy,yaw,prms:Math.sqrt(pitch*10/dt),rrms:Math.sqrt(roll*10/dt),top,power,clipped:sim.clipped}
 }
 parentPort.on('message',task=>parentPort.postMessage(run(task)))
}else{
 const pool=Array.from({length:4},()=>new Worker(new URL(import.meta.url)))
 async function batch(tasks){
   const out=[]
   let i=0
   await Promise.all(pool.map(async w=>{
    while(i<tasks.length){
     const k=i++
     out[k]=await new Promise((resolve,reject)=>{w.once('message',resolve);w.postMessage(tasks[k])})
    }
   }))
   return out
 }
 for await(const line of readline.createInterface({input:process.stdin})){
   const tasks=JSON.parse(line)
   if(tasks==='exit')break
   console.log(JSON.stringify(await batch(tasks)))
 }
 for(const w of pool)await w.terminate()
}
