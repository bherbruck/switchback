import {Simulation} from './simulation.mjs'
import {Hind} from './hind.mjs'
import load from '@mujoco/mujoco'
import {writeFileSync,readFileSync} from 'node:fs'
import {createInterface} from 'node:readline'
const mj=await load()
const clip=(x,m)=>Math.min(m,Math.max(-m,x))
function observe(s){
 const {M,d,toes}=s
 mj.mj_subtreeVel(M,d)
 const r=d.xmat,h=Math.atan2(-r[10],r[13]),c=Math.cos(h),a=Math.sin(h)
 const l=toes[2]*3,b=toes[3]*3,p=d.geom_xpos,o=d.subtree_com,v=d.subtree_linvel,H=d.subtree_angmom
 const x=c*(o[3]-(p[l]+p[b])/2)+a*(o[4]-(p[l+1]+p[b+1])/2)
 const V=v[3]*c+v[4]*a+(H[4]*c-H[3]*a)/.42-x*v[5]/.263
 return [x,V,Math.atan2(r[15],r[17]),-d.qvel[4]]
}
if(process.argv.includes('ref')){
 const s=new Simulation(mj)
 s.tick(950);s.action('hind');s.manual([1,0,0,0])
 const h=s.hind,r=[]
 for(let i=-525;i<1300;i++){
  if(i>=0&&i%10===0)r.push(observe(s))
  s.step()
 }
 console.log(h.pulse,r.filter((v,i)=>i>=30&&i%5===0).map(a=>a.map(x=>+x.toFixed(3))))
 writeFileSync('reference.json',JSON.stringify(r))
 process.exit()
}
const ref=JSON.parse(readFileSync('reference.json'))
function adjust(h,s,w){
 const t=h.count
 if(t<320)return
 if(t%10===0){
  const x=observe(s),[dx,dv,dp,ds]=x.map((v,j)=>v-ref[t/10][j])
  const zone=t<590?0:t<840?1:t<1030?2:3,i=zone*6
  const u=clip((w[i]||0)*.055+dx*w[i+1]*3+dv*w[i+2]*.55+dp*w[i+3]+ds*w[i+4]*.05,.23)
  h.f=(h.f||0)*.5+.5*u
  h.k=(h.k||0)*.5+.5*(u*w[i+5])
 }
 const early=Math.max(0,1-Math.abs(t-460)/140)
 const late=Math.max(0,1-Math.abs(t-650)/170)
 for(const j of [1,4]){
  h.u[j]=Math.min(1.54,Math.max(-.48,h.u[j]+.10*(early*w[24]+late*w[25])))
  h.u[j+1]=Math.min(-.025,Math.max(-2.02,h.u[j+1]+.10*(early*w[26]+late*w[27])))
 }
 const r=Math.min(1,(t-320)/42,(1200-t)/72)
 for(const j of [7,10]){
  h.u[j]=Math.min(1.54,Math.max(-.48,h.u[j]+r*h.f))
  h.u[j+1]=Math.min(-.025,Math.max(-2.02,h.u[j+1]+r*h.k+.08*(early*w[28]+late*w[29])))
 }
}
let cached=new Map()
function task(seed,w,sub,end){
 const id=seed+'-'+sub
 if(!cached.has(id)){
  if(cached.size>=12){
    const first=cached.keys().next().value
    let [s,d]=cached.get(first);d.delete();s.dispose();cached.delete(first)
  }
  const s=new Simulation(mj,2,427,{motorSeed:seed,substeps:sub})
  s.tick(950);s.action('hind');s.manual([1,0,0,0]);s.hind.shadow=true;s.hind.search=null;s.hind.pulse=0;s.tick(845)
  cached.set(id,[s,new mj.MjData(s.M)])
 }
 const [s,d]=cached.get(id)
 const tmp={mj,M:s.M,d,toes:s.toes,steps:s.steps,clipped:0,input:s.input,target:s.target,drives:s.drives.fork(d)}
 const h=new Hind(tmp,s.hind.net);h.search=null; mj.mj_forward(tmp.M,d)
 h.count=320;h.shadow=true;h.pulse=0;h.plant=525
 const rise=h.rise.bind(h)
 h.rise=()=>{rise();adjust(h,tmp,w)}
 let loss=0,snap=[],max=0,min=.1,hits=0
 for(let t=320;t<end;t++){
  h.step(tmp)
  if(t>=465&&t<1030&&t%4===0){
    for(const i of [17,24]){
      const p=d.geom_xpos,R=d.geom_xmat
      const height=p[i*3+2]-Math.abs(R[i*9+6])*.056-Math.abs(R[i*9+7])*.014-Math.abs(R[i*9+8])*.001143
      min=Math.min(height,min)
      if(height<.0005)hits++
    }
  }
  if((t+1)%50!==0)continue
  const [x,v,p,spin]=observe(tmp),[a,b,c,e]=ref[Math.min(120,(t+1)/10)]
  if(t>=590&&((t+1)%200===0||t+1===end))snap.push(Math.round(p*1e3))
  if(t<590)continue
  const z=t<1200?Math.abs((x-a)+.165*(v-b))*12+Math.abs(p-c)*2+Math.abs(spin-e)*.05:Math.abs(p-1.098)*4+Math.abs(d.xmat[16])*1.7
  loss+=Math.log1p(z)*(t>=1199?1.8:t<790?.3:1)
  if(t>=1199)max=Math.max(max,Math.abs(p-1.098))
  if(t>=1199&&max>.34){loss+=(end-t-1)*.04;break}
 }
 return [+(loss+Math.max(0,.002-min)*950+Math.min(hits,45)*.21).toFixed(5),Math.round(min*1e5),hits,...snap]
}
for await(const line of createInterface({input:process.stdin})){
 const [seed,w,sub=3,end=1600]=JSON.parse(line)
 console.log(JSON.stringify(task(seed,w,sub,end)))
}
