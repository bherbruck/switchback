import takeoff from './takeoff.json' with {type:'json'}
export function* choose(sim,h,Hind){
  const {M,mj,steps,pushUntil}=sim
  const [d0,d1]=sim.launchData??=[new mj.MjData(M),new mj.MjData(M)]
  const root={mj,M,scene:2,terrain:{rig:false},launchTrial:true,d:d0,drives:sim.drives.fork(d0),toes:sim.toes,steps:0,clipped:0,input:sim.input,target:sim.target}
  const start=new Hind(root,h.net)
  start.entry=h.entry;start.shadow=true
  // All candidates share plant and the first 300 ms. Roll this prefix out once.
  for(let i=0;i<825;i++){
    d0.xfrc_applied[7]=steps+i<pushUntil?45:0
    start.step(root)
    yield
  }
  // Up to eight rollouts fit into 825 live ticks at sixteen preview steps per tick.
  // The private simulation sees the same gear positions and pending bus packets.
  const upper=['RLupper','RRupper'].map(name=>{
    const geom=M.geom(name),id=geom.id
    geom.delete()
    return id
  })
  for(const feedback of takeoff){
    const trial={...root,drives:root.drives.fork(d1),d:d1,input:sim.input}
    const alt=new Hind(trial,h.net)
    Object.assign(alt,{shadow:true,plant:525,count:300,feedback})
    let score=0,pitch=0,clearance=Infinity
    const points=d1.geom_xpos,rot=d1.geom_xmat,size=M.geom_size
    while(alt.count<1800){
      alt.step(trial)
      if(alt.count>=430&&alt.count<1200){
        // Low corner of each upper-leg box relative to the flat floor.
        for(const i of upper){
          const j=3*i,k=9*i+6
          const z=points[j+2]-Math.abs(rot[k])*size[j]-Math.abs(rot[k+1])*size[j+1]-Math.abs(rot[k+2])*size[j+2]
          clearance=Math.min(clearance,z)
        }
      }
      if(alt.count===1200){
        pitch=alt.pitch
        score+=.4*((pitch-1.076)/.05)**2
      }
      if(alt.count>=1200&&alt.count%10===0){
        score+=.025*((alt.pitch-1.098)/.045)**2+.01*(d1.xmat[16]/.04)**2
        if(Math.abs(alt.pitch-1.098)>.18){score+=50+(1800-alt.count)/20;break}
      }
      yield
    }
    score+=Math.max(0,.001-clearance)*3000+(clearance<=0?16:0)
    if(h.best===undefined||score<h.best){
      h.feedback=feedback;h.best=score;h.forecastPitch=pitch
    }
    if(score<1.05)break
  }
}
