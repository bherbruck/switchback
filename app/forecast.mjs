import belly from './belly.json' with {type:'json'}
import roll from './roll.json' with {type:'json'}
import down from './down.json' with {type:'json'}
import hook from './hook.json' with {type:'json'}
import finish from './finish.json' with {type:'json'}
import shift from './shift.json' with {type:'json'}
import {servoStep} from './servo.mjs'

// A branch contains cumulative durations (ms) and actual 12-servo commands.
// The prediction shares the collision model, never the live MjData.
function motion(rows,side){
  return rows.map(([t,...a])=>[t,Float64Array.from({length:12},(_,k)=>
    a[(k+(side<0?3:0))%6]*(k%3===0?side:1))])
}
function join(a,t,b){
  const rows=a.filter(([end])=>end<=t)
  if(!rows.length||rows.at(-1)[0]<t)rows.push([t,a[rows.length]?.[1]??down.stance])
  return rows.concat(b.map(([end,u])=>[end+t,u]))
}
const fallback=motion(belly,1)
const variants=[[0,0],[-60,-50],[-30,50],[0,50],[30,-25],[-60,50],[-30,25],[30,50],[-90,0],[60,25],[-30,-50],[0,-25],[60,-50],[30,0],[-60,0],[-30,0]]
const sideRoll=roll.map((u,i)=>[(i+1)*165,...u])
const save=d=>[d.time,d.qpos.slice(),d.qvel.slice(),d.qacc_warmstart.slice()]
function restore(d,[t,q,v,w]){
  d.time=t;d.qpos.set(q);d.qvel.set(v);d.qacc_warmstart.set(w)
}
export function* predict(s,rec){
  const {mj,M}=s,d=s.p.data,test={mj,M,d,clipped:0,steps:0}
  const u=new Float64Array(12)
  mj.mj_copyState(M,s.d,d,mj.mjtState.mjSTATE_INTEGRATION.value)
  for(let t=1;t<rec.settle;t++){
    rec.gather(t,u)
    d.xfrc_applied[7]=s.steps+t-1<s.pushUntil?45:0
    servoStep(test,u)
    yield
  }
  d.xfrc_applied[7]=0
  const start=save(d),lean=d.xmat[16],up=d.xmat[17],sign=lean<0?-1:1
  if(up>.5)return
  const clearance=()=>{
    const c=d.subtree_com
    let min=Infinity
    for(const {pos,size} of s.terrain.blocks){
      const gap=i=>Math.max(0,Math.abs(c[3+i]-pos[i])-size[i])
      if(size[2]>.025)min=Math.min(min,Math.hypot(gap(0),gap(1)))
    }
    return min
  }
  const room=clearance()
  let best=-Infinity
  const pool=[]
  rec.path=fallback
  rec.probes=0
  function* attempt(path,state,begin,end,label,branch=false){
    restore(d,state)
    let k=0,peak=-1,score=-Infinity,hit=null
    rec.probes++
    for(let t=begin;t<end;t++){
      while(k<path.length&&path[k][0]<=t)k++
      servoStep(test,k===path.length?down.stance:path[k][1])
      yield
      if(t%10!==9)continue
      const R=d.xmat,v=d.qvel
      const h=R[17],speed=-Math.sign(R[16])*v[3]
      peak=Math.max(h,peak)
      if(branch&&!hit&&h>-.55&&Math.abs(R[16])>.6){
        hit={t:t+1,state:save(d),side:R[16]<0?-1:1,path,label,rate:speed}
      }
      score=Math.max(score,h+.065*speed)
      if(!branch&&t>=begin+500&&h<-.72&&speed<2)break
      if(branch&&hit&&t>=hit.t+280)break
    }
    const win=!branch&&d.xmat[17]>.92
    const value=(win?10:0)+peak+.28*score+.4*d.xmat[17]
    if(hit)pool.push({...hit,score:peak+.2*score+.02*hit.rate})
    if(value>best){best=value;rec.path=path;rec.choice=label}
    return win
  }
  if(up>-.65){
    for(const side of [sign,-sign]){
      if(yield* attempt(motion(sideRoll,side),start,0,1520,'side '+side))return
    }
  }
  // A wall can stop a leg before the first swing. Compare short shuffles
  // against the obstacle boxes, then replan once from the real landing.
  if(room<.31&&!rec.retry){
    if(yield* attempt(fallback,start,0,3370,'original'))return
    const moves=shift.flatMap((rows,i)=>[1,-1].map(side=>motion(rows,side)))
    let current=start,prefix=[],elapsed=0,gap=room
    for(let pass=0;pass<2;pass++){
      let next
      for(const path of moves){
        if(elapsed+path.at(-1)[0]>3360)continue
        restore(d,current)
        rec.probes++
        let k=0
        for(let t=0;t<path.at(-1)[0];t++){
          while(path[k][0]<=t)k++
          servoStep(test,path[k][1])
          yield
        }
        const space=clearance()
        if(space>gap+.001){
          gap=space
          next=save(d)
          rec.path=prefix.concat(path.map(([end,u])=>[end+elapsed,u]))
          rec.choice='shift wall '+(pass+1)
        }
      }
      if(!next)break
      if(gap>.315)return
      prefix=rec.path
      elapsed=prefix.at(-1)[0]
      current=next
    }
    if(elapsed)return
  }
  // Longer reversals can harvest the downhill swing on a steep bank.
  if(Math.abs(lean)>.1||room<.25){
    for(const dt of (rec.retry?[278,295,248]:[285,265,228])){
      for(const side of [sign,-sign]){
        const rows=Array.from({length:7},(_,i)=>{
          const r=i%2?-.556:.556
          return [430+i*dt,r,0,-.01,r,0,-.01]
        })
        const path=motion(rows,side)
        yield* attempt(path,start,0,Math.min(2040,path.at(-1)[0]),'pendulum '+side+' '+dt,true)
      }
      if(pool.length&&(yield* finishBest(1)))return
    }
  }
  const mid=[]
  for(const side of [sign,-sign]){
    const path=motion(belly,side)
    restore(d,start)
    let k=0
    for(let t=0;t<1000;t++){
      while(t>=path[k][0])k++
      servoStep(test,path[k][1])
      yield
    }
    mid.push([side,path,save(d)])
  }
  function* finishBest(count){
    pool.sort((a,b)=>b.score-a.score)
    for(const m of pool.splice(0,count)){
      for(const [name,path] of [
        ['hook',join(m.path,m.t,motion(hook,m.side))],
        ['sweep',join(m.path,m.t+215,motion(finish,m.side))],
        ['full',m.path]
      ]){
        if(yield* attempt(path,m.state,m.t,path.at(-1)[0]+460,m.label+' '+name))return true
      }
    }
    return false
  }
  for(const [i,[a,b]] of variants.entries()){
    for(const [side,base,state] of mid){
      const path=base.map(([t,u],j)=>[t+(j>=7?a:0)+(j>=8?b:0),u])
      yield* attempt(path,state,1000,1840+a+b,side+' '+i,true)
    }
    if(i%4===3&&pool.length&&(yield* finishBest(2)))return
    if(i===7&&!rec.retry&&s.scene===4&&best<.15){
      // A thin rail may pin the hip. Move laterally before the final try.
      rec.path=motion(shift[2],sign)
      rec.choice='shift rail'
      return
    }
  }
  yield* finishBest(6)
}
