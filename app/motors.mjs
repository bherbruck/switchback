// Provisional sensitivity model. Each gear train uses a shaft inertia
// in output radians and two unilateral stops at half the total lash.
const tick=Math.PI/2048,rad=Math.PI/180
const clamp=(x,a,b)=>Math.min(b,Math.max(a,x))
export function sample(seed){
 let z=seed>>>0
 const rand=()=>((z=(Math.imul(z,1664525)+1013904223)>>>0)/4294967296)
 const range=(a,b)=>a+(b-a)*rand()
 const voltage=range(10.5,12.5),period=5+Math.floor(rand()*9),latency=1+Math.floor(rand()*6),play=range(.09,.5)
 const slope=range(.9,1.1),power=range(.9,1.06),sag=range(.05,.52)
 const drives=Array.from({length:12},()=>({
  gap:clamp(play+range(-.09,.09),.03,.5),kp:30*slope*range(.94,1.06),
  kd:.50*range(.88,1.13),zero:range(-.18,.18)*rad,drag:.035*range(.8,1.25),
  friction:.015*range(.6,1.6),v:4.712389*range(.94,1.06),
  force:2.94*power*range(.94,1.06),slew:range(210,740)
 }))
 return {seed,voltage,sag,period,latency,drives}
}
export function splitXML(xy,p,sub){
  // Rotor proxies in output radians. The two soft stops of a joint
  // difference tendon are the two gear flanks. Keep total armature constant.
  let tc=.002/sub,i=0,bodies='',links=''

  xy=xy.replaceAll('armature=".00015"','armature=".00003"')
  xy=xy.replace(/<motor name="(\w+)" joint="\w+"/g,(_,n)=>{
    const h=p.drives[i++].gap*.5*rad
    bodies+='<body><inertial pos="0 0 0" mass=".0001" diaginertia=".00012 .00012 .00012"/><joint type="hinge" name="shaft'+n+'"/></body>'
    links+='<fixed limited="true" range="-'+h+' '+h+'" solimplimit=".99 .99 .001" solreflimit="'+tc+' 1"><joint joint="'+n+'" coef="1"/><joint joint="shaft'+n+'" coef="-1"/></fixed>'
    return '<motor name="'+n+'" joint="shaft'+n+'"'
  })
  return xy.replace('</worldbody>',bodies+'</worldbody><tendon>'+links+'</tendon>')
}

export function createDrives(sim,p,sub,copy){
 const {mj,M,d}=sim
 if(!copy){
  M.opt.timestep=.001/sub
  for(let k=0;k<12;k++){
   M.dof_damping[k+6]=p.drives[k].drag
   M.dof_frictionloss[k+6]=p.drives[k].friction
  }
  d.qpos.set(d.qpos.slice(7,19),19)
 }
 const state={seed:p.seed,voltage:p.voltage,load:p.voltage,period:p.period,latency:p.latency,
   rms:0,gap:p.drives.reduce((a,m)=>a+m.gap,0)/12,peak:0}
 const held=d.qpos.slice(7,19),queue=[],prev=new Float64Array(12)
 const observed=new Float64Array(18),readings=[],obs={qvel:observed}
 // Track each shaft separately. This is a load proxy, not temperature.
 const sum=new Float64Array(12),history=new Float64Array(12000)
 let n=0,load=0,peak=0,sat=0
 if(copy){
   n=copy.n;load=copy.load;peak=copy.peak;sat=copy.sat
   held.set(copy.held);prev.set(copy.prev);observed.set(copy.observed)
   queue.push(...copy.queue);readings.push(...copy.readings)
   sum.set(copy.sum);history.set(copy.history);Object.assign(state,copy.state)
 }
 function fork(target){
   mj.mj_copyState(M,d,target,mj.mjtState.mjSTATE_INTEGRATION.value)
   return createDrives({mj,M,d:target},p,sub,{n,load,peak,sat,held,prev,observed,queue,readings,sum,history,state})
 }
 function feedback(v){
   if(n%p.period===0){
    const w=v.qvel.slice(0,18)
    for(let j=6;j<18;j++)w[j]=.04*Math.round(w[j]/.04)
    if(n===0)observed.set(w)
    readings.push([n+p.latency,w])
   }
   while(readings[0]?.[0]<=n)observed.set(readings.shift()[1])
   obs.qpos=v.qpos;obs.sensordata=v.sensordata
   return obs
 }
 function step(u){
   if(n%p.period===0)queue.push([n+p.latency,Float64Array.from(u,x=>tick*Math.round(x/tick))])
   if(queue[0]?.[0]<=n)held.set(queue.shift()[1])
   const q=d.qpos,v=d.qvel,c=d.ctrl
   const volts=(p.voltage-p.sag*clamp(load/7,0,1))/12
   let limited=false
   const offset=n%1000*12
   for(let j=0;j<12;j++){
     sum[j]-=history[offset+j]
     history[offset+j]=0
   }
   for(let i=0;i<sub;i++){
    let effort=0
    for(let j=0;j<12;j++){
     const m=p.drives[j],e=held[j]-tick*Math.round((q[7+j]+m.zero)/tick)
     const tau=m.kp*e-m.kd*v[j+6],w=v[j+18]
     const cap=tau*w>0?clamp(m.force*(volts-Math.abs(w)/m.v),0,1.6):1.6
     const request=clamp(tau,-cap,cap)
     if(Math.abs(request-tau)>1e-6)limited=true
     const delta=m.slew*.001/sub
     c[j]=prev[j]=clamp(clamp(request,prev[j]-delta,prev[j]+delta),-cap,cap)
     state.peak=Math.max(state.peak,Math.abs(c[j]))
     history[offset+j]+=c[j]*c[j]/sub
     effort+=Math.abs(c[j])
     peak=Math.max(peak,Math.abs(q[j+7]-q[j+19])/rad-m.gap/2)
    }
    load+=(effort-load)*.08/sub
    mj.mj_step(M,d)
   }
   let high=0
   for(let j=0;j<12;j++){
     sum[j]+=history[offset+j]
     high=Math.max(high,sum[j])
   }
   state.rms=Math.sqrt(high/Math.min(n+1,1000))
   if(limited)sat++
   n++
   state.load=volts*12
   return limited
 }
 return {feedback,step,state,fork,stats:()=>({peak,sat})}
}
