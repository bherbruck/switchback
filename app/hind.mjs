import down from './down.json' with {type:'json'}
import k from './steer.json' with {type:'json'}
const ease=v=>(v=Math.max(0,Math.min(1,v)),v*v*(3-2*v))
import rigPolicy from './rig-hind.json' with {type:'json'}
import terrain from './terrain.json' with {type:'json'}
import policy from './after-hind.json' with {type:'json'}
const clamp=(v,l,h)=>Math.max(l,Math.min(v,h))
const {sin,cos,atan2}=Math
import {servoStep} from './servo.mjs'
export class Hind {
  constructor(sim,config=sim.terrain?.rig?rigPolicy:[0,1,3].includes(sim.scene)?terrain:policy){
    this.toes=sim.toes
    this.entry=sim.steps?Array.from(sim.target):down.stance
    this.plant=0;this.desc=0;this.lat=0;this.err=0;this.prev=null;this.want=true
    this.stage='Planting';this.lift=0;this.travel=0

    this.net=config;this.count=0;this.vel=0;this.u=new Float64Array(12)
    this.speed=config.speed;this.stepCount=0;this.travel=0
    this.heading=atan2(-sim.d.xmat[10],sim.d.xmat[13]);this.turn=0
  }
  rise(){
    const {dt,control:c}=this.net
    const t=this.count+(this.pulse||0)*ease((this.count-530)/180)*ease((1040-this.count)/175),k=Math.floor(t/dt),x=t%dt+1
    for(let j=0;j<12;j++){
      const value=((c[0][k][j]*x+c[1][k][j])*x+c[2][k][j])*x+c[3][k][j]
      this.u[j]=clamp(value,[-.52,-.48,-2.02][j%3],[.52,1.54,-.025][j%3])
    }
  }
  walk(sim,t){
    const {M,mj,d}=sim
    mj.mj_subtreeVel(M,d)
    const {a,bias:b}=this.net,u=this.u
    const pos=d.geom_xpos,com=d.subtree_com,v=d.subtree_linvel,H=d.subtree_angmom,R=d.xmat
    const yaw=atan2(-R[10],R[13]),c=cos(yaw),s=sin(yaw)
    const lToe=3*this.toes[2],rToe=3*this.toes[3]
    const dx=com[3]-(pos[lToe]+pos[rToe])*.5,dy=com[4]-(pos[lToe+1]+pos[rToe+1])*.5
    const X=dx*c+dy*s,Y=-dx*s+dy*c
    const V=v[3]*c+v[4]*s+(H[4]*c-H[3]*s)/.42-X*v[5]/.263
    const p=atan2(R[15],R[17])-1.0978306882658972
    const spin=-d.qvel[4],roll=R[16],rr=d.qvel[3]*.456+d.qvel[5]*.89
    const phase=t*Math.PI/a[0],S=sin(phase),C=cos(phase),ramp=Math.min(1,(t+.04)/.19)
    const [f,l,r]=sim.input
    const den=Math.max(1,Math.hypot(f,l,r))
    const adj=t<.24?0:1
    const speedGoal=this.want?(-.022+(f>0?.137:.062)*f/den):.115
    this.speed+=.033*adj*(speedGoal-this.speed)
    this.turn+=.033*adj*((this.want?.78*r/den:0)-this.turn)
    this.lat+=.033*adj*((this.want?.80*l/den:0)-this.lat)
    const slow=(.115-this.speed)/.16
    this.err=clamp(this.err+.005*this.turn*.48-sin(yaw-(this.prev??yaw)),-.29,.29)
    this.prev=yaw
    const cp=X+V*a[1]+p*a[2]
    const speed=this.speed,request=a[3]*(cp-a[4]*speed)+speed+a[5]*p+a[6]*spin
    this.vel+=clamp(.005/a[7],0,1)*(clamp(request,-.31,.31)-this.vel)
    const stride=this.vel*a[0]*.5*ramp
    const turn=clamp(-a[8]*this.err+a[9]*Y+a[10]*roll+a[11]*rr,-.009,.009)
    let x1=slow*(k[0]*C+k[1]*S)+stride*(-C+a[12]*S)+ramp*(a[13]*C+a[14]*S)+turn
    let z1=slow*(k[2]*S+k[3]*C)+ramp*(a[15]*S+a[16]*C+a[17]*sin(phase*3)+a[18]*cos(phase*3))+a[19]+a[20]*roll+a[21]*rr
    let z2=ramp*(a[22]*cos(2*phase)+a[23]*sin(2*phase))+clamp(a[24]*p+a[25]*V,-.009,.009)
    let x2=slow*(k[4]+k[5]*cos(2*phase)+k[6]*sin(2*phase))+ramp*(a[26]*cos(2*phase)+a[27]*sin(2*phase))+clamp(a[28]*p+a[29]*V,-.009,.009)
    z2+=slow*(k[7]+k[8]*cos(2*phase)+k[9]*sin(2*phase))
    let lr=0
    for(let i=0;i<2;i++){
      const q=10+i*10,cmd=i?this.lat:this.turn
      x1+=cmd*k[q];x2+=cmd*(k[q+1]*C+k[q+2]*S);z1+=cmd*k[q+3]
      z2+=cmd*(k[q+4]*C+k[q+5]*S);lr+=cmd*(k[q+6]*C+k[q+7]*S)
    }
    for(let j=0;j<2;j++){
      const side=1-2*j,x=x2+x1*side,zz=z2+z1*side
      u[3*j]=k[19]*this.turn+k[29]*this.lat+b[3*j]+side*(a[30]*p+a[31]*V)+ramp*(a[32]*S+a[33]*C)
      u[3*j+1]=b[3*j+1]+a[34]*p+a[35]*V+side*ramp*(a[36]*S+a[37]*C)
      u[3*j+2]=b[3*j+2]+a[38]*p+a[39]*V
      u[6+3*j]=side*lr+k[18]*this.turn+k[28]*this.lat+slow*(k[30]*S+k[31]*C)+b[6+3*j]+side*(a[40]*p+a[41]*V)+ramp*(a[42]*S+a[43]*C)
      u[7+3*j]=b[7+3*j]-10.9758726*x+8.39538458*zz
      u[8+3*j]=b[8+3*j]+9.95983344*x-20.7327331*zz
    }
  }
  predict(sim){
    // Compare short launch continuations in the planner's private MuJoCo data.
    // The live state only receives the winning joint-target adjustment.
    const {mj,M}=sim,d=sim.p.data
    const i=(this.count-240)/40
    if(this.best<1.1)return
    const timings=this.net===policy?[6,3,-3,0,-2,5,-5]:this.net===rigPolicy?[0,2,4,-2,-4,6,-6]:[0,2,-2,4,-4,7,-7]
    const p=timings[i]
    mj.mj_copyState(M,sim.d,d,mj.mjtState.mjSTATE_INTEGRATION.value)
    const virtual={mj,M,d,toes:sim.toes,steps:0,clipped:0,input:[1,0,0,0],target:sim.target}
    const alt=new Hind(virtual,this.net)
    alt.plant=1000;alt.count=this.count;alt.pulse=p;alt.shadow=true
    let score=0
    while(alt.count<1650){
      alt.step(virtual)
      if(alt.count===1200)score+=((alt.pitch-1.076)/.032)**2
      if(alt.count>1200&&alt.count%10===0){
        score+=.03*((alt.pitch-1.098)/.033)**2+.015*(d.xmat[16]/.035)**2
      }
      if(alt.count>1200&&Math.abs(alt.pitch-1.098)>.18){score+=90;break}
    }
    score+=.0004*virtual.clipped+Math.abs(p)*.007
    if(i===0||score<this.best){this.pulse=p;this.best=score}
  }
  step(sim){
    const {d,mj,M}=sim
    if(this.plant<525){
      const w=ease(++this.plant/240)
      for(let j=0;j<12;j++)this.u[j]=this.entry[j]*(1-w)+down.stance[j]*w
      if(!this.want&&this.plant>260)this.done=true
    }else if(this.count<1200){
      if(!this.shadow&&this.count>=240&&this.count<520&&this.count%40===0)this.predict(sim)
      this.stage='Hop up';this.rise();this.count++
      this.lift=ease((this.count-280)/690)
    }else{
      const time=this.count-1200
      if(this.want)this.delay=0
      else this.delay=(this.delay||0)+1
      const phase=time%(2000*this.net.a[0])
      if(!this.desc&&!this.want&&this.delay>410&&phase<1){
        this.desc=1;this.release=this.u.slice()
      }
      if(this.desc){
        this.stage='Landing'
        const c=down.coeff,t=this.desc-1,i=Math.floor(t/100),x=t%100+1
        for(let j=0;j<12;j++){
          const v=((c[0][i][j]*x+c[1][i][j])*x+c[2][i][j])*x+c[3][i][j]
          this.u[j]=v+(this.release[j]-down.start[j])*(1-ease(t/120))
        }
        this.lift=1-ease((t-70)/520)
        if(++this.desc>900)this.done=true
      }else{
        this.stage=!this.want?'Set down':sim.input.slice(0,3).some(Boolean)?'Biped':'Balancing'
        if(time%5===0)this.walk(sim,time*.001)
        this.count++
      }
    }
    servoStep(sim,this.u)
    const com=d.subtree_com,R=d.xmat
    if(this.count>=1200&&!this.desc){
      if(this.count===1200){this.x0=com[3];this.y0=com[4]}
      this.travel=Math.hypot(com[3]-this.x0,com[4]-this.y0)
    }
    this.heading=atan2(-R[10],R[13])
    const pitch=atan2(R[15],R[17])
    this.pitch=pitch
    this.z=com[5]
  }
}
