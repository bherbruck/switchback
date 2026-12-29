import load from '@mujoco/mujoco'
import {Simulation} from './simulation.mjs'
import fs from 'node:fs'
const s=new Simulation(await load())
const frames=[]
const hulls=Object.entries(JSON.parse(fs.readFileSync('../hardware/Legs/hulls.json','utf8'))).map(([i,v])=>[+i,Float64Array.from(v)])
const events={}
for(const [j] of hulls)events[j]={minmm:1000,time:0,count:0}

let prior='',toggle=false,peak=0,contacts=0
const route=[[0,'W'],[1250,'WU'],[3250,'W'],[4250,'WQ'],[6600,'A'],[8050,'E'],[9080,'S'],[10100,''],[11100,'U'],[11900,'W'],[13400,'WE'],[15000,'W'],[16200,'']]
let i=0;const map=new Map();console.log("Toes",s.toes);
for(let t=0;t<17000;t++){
 const [when,cmd]=route[i]
 if(t===when){
  s.manual(['W','A','Q'].map((k,j)=>+cmd.includes(k)-cmd.includes('SDE'[j])).concat(0))
  if(cmd.includes('U'))s.action('hind')
  console.log(t,cmd,s.state().heading.toFixed(1),s.state().tilt.toFixed(1),s.d.subtree_com[3].toFixed(3),s.d.subtree_com[4].toFixed(3))
  prior=cmd;i=Math.min(i+1,route.length-1)
 }
 if(t===Math.round(frames.length*1000/30)){
  const d=s.state()
  frames.push({t,cmd:prior,lift:d.lift,mode:d.upright?d.stage:'Quadruped',q:[...s.d.qpos],com:[...s.d.subtree_com.slice(3,6)]})
 }
 s.tick(1)
 const T=s.matrices()
 for(let [j,v] of hulls){
 let h=100,ix=j*16+8,a=T[ix],b=T[ix+1],c=T[ix+2],d=T[ix+3]
 for(let k=0;k<v.length;k+=3)h=Math.min(h,a*v[k]+b*v[k+1]+c*v[k+2]+d)
 const evt=events[j]
 if(h*1e3<evt.minmm){evt.minmm=h*1e3;evt.time=t;for(let k=0;k<v.length;k+=3)if(h===a*v[k]+b*v[k+1]+c*v[k+2]+d){evt.xyz=Array.from(v.slice(k,k+3),x=>+(x*1000).toFixed(3));break}}
 if(h<0)evt.count++
 }
 if(s.hind?.count>1200&&!s.hind.desc)peak=Math.max(peak,Math.abs(s.hind.pitch-1.098))
 for(let j=0;j<s.d.ncon;j++){let ar=s.d.contact,it=ar.get(j),[a,b]=it.geom;const dist=it.dist;it.delete();ar.delete();if(!((a===0&&s.toes.includes(b))||(b===0&&s.toes.includes(a)))){
 const n=x=>{let o=s.M.geom(x);const v=o.name;o.delete();return v}
 const pair=n(a)+'/'+n(b)
 let r=map.get(pair)||{start:t,count:0,min:0}
 r.count++;r.end=t;r.min=Math.min(r.min,dist)
 map.set(pair,r)
}}
}
console.log(map,events)
fs.writeFileSync('../hardware/Legs/CADGround.json',JSON.stringify({events,contacts:Object.fromEntries(map)},null,2))
if(peak>.2||contacts||s.revision!==1||s.hind||s.steps!==17000)throw Error('motion check failed')

s.dispose()
