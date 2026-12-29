import {adjust} from './catch.mjs'
import balance from './balance.json' with {type:'json'}
import {choose} from './launch.mjs'
import rough from './rough.json' with {type:'json'}
const hillTimes=[-18,12,0,-12,30,-6,21,-21,6,39,-15,15,48,-9,27,3,-24,36]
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
  constructor(sim,config=sim.terrain?.rig?rigPolicy:[0,1].includes(sim.scene)?terrain:policy){
    this.toes=sim.toes
    if(!sim.launchTrial&&sim.drives&&sim.scene===2&&!sim.terrain.rig)this.search=choose(sim,this,Hind)
    this.rough=!sim.terrain?.rig&&(sim.scene===3||sim.scene===4)
    this.hills=this.rough&&sim.scene===3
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
      let adjust=0
      if(this.hills&&this.count>=240){
        const h=rough.lift,m=Math.min(6,Math.floor((this.count-240)/120)),v=this.count-239-m*120
        adjust=((h[0][m][j]*v+h[1][m][j])*v+h[2][m][j])*v+h[3][m][j]
      }
      this.u[j]=clamp(value+adjust,[-.52,-.48,-2.02][j%3],[.52,1.54,-.025][j%3])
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
    // Trained on the flat course with varied drive dynamics. Distances in metres.
    if(sim.drives && sim.scene===2 && !sim.terrain?.rig){
      const w=balance
      const dev=V-speed, cpErr=X+.184*V-.163*speed
      x1+=clamp(w[0]*S+w[1]*C+w[2]*C*cpErr+w[3]*S*cpErr,-.011,.011)
      z1+=clamp(w[4]*S+w[5]*C+w[6]*roll+w[7]*rr,-.007,.007)
      x2+=clamp(w[8]*p+w[9]*spin+w[10]*dev+w[11]*cpErr+w[12]*sin(2*phase)+w[13]*cos(2*phase)+w[14],-.014,.014)
      z2+=clamp(w[15]*p+w[16]*spin+w[17]*dev+w[18]*cpErr+w[19]*sin(2*phase)+w[20]*cos(2*phase)+w[21],-.009,.009)
    }
    let lr=0
    if(this.rough){
      // Trained residuals use motion of the body and feet. No height field or obstacle lookup.
      const w=this.hills?rough.w:rough.rail, blend=clamp((t-.06)*4,0,1)*clamp((this.speed+.015)/.13,0,1)
      const latV=-v[3]*s+v[4]*c-(H[3]*c+H[4]*s)/.42
      const dz=pos[lToe+2]-pos[rToe+2], dev=V-speed,st=sin(2*phase),ct=cos(2*phase)
      x1+=blend*(w[0]*S+w[1]*C-w[2]*this.err+w[3]*Y+w[4]*roll+w[5]*rr+w[6]*latV)
      z1+=blend*(w[7]*S+w[8]*C+w[9]*roll+w[10]*rr+w[11]*latV+w[12]*Y+w[13]*dz)
      x2+=blend*(w[14]+w[15]*ct+w[16]*st+w[17]*p+w[18]*dev+w[19]*spin)
      z2+=blend*(w[20]+w[21]*ct+w[22]*st+w[23]*p+w[24]*dev)
      lr+=blend*(w[25]*S+w[26]*C+w[27]*roll+w[28]*rr+w[29]*(Y+.16*latV))
    }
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
    const {mj,M,d}=sim.preview()
    const i=(this.count-240)/(this.hills?16:40)
    if(this.best<(this.hills?.65:1.1))return
    const timings=this.hills?hillTimes:this.net===policy?[6,3,-3,0,-2,5,-5]:this.net===rigPolicy?[0,2,4,-2,-4,6,-6]:[0,2,-2,4,-4,7,-7]
    const p=timings[i]
    const virtual={mj,M,d,toes:sim.toes,steps:0,clipped:0,input:[1,0,0,0],target:sim.target}
    const alt=new Hind(virtual,this.net)
    alt.rough=this.rough;alt.hills=this.hills;alt.plant=1000;alt.count=this.count;alt.pulse=p;alt.shadow=true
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
    if(this.search&&!this.searchDone){
      for(let i=0;i<16;i++)if(this.search.next().done){this.searchDone=true;break}
    }
    if(this.plant<525){
      const w=ease(++this.plant/240)
      for(let j=0;j<12;j++)this.u[j]=this.entry[j]*(1-w)+down.stance[j]*w
      if(!this.want&&this.plant>260)this.done=true
    }else if(this.count<1200){
      if(!this.shadow&&!this.search&&this.count>=240&&(this.hills?this.count<528&&this.count%16===0:this.count<520&&this.count%40===0))this.predict(sim)
      this.stage='Hop up';this.rise()
      if(this.feedback)adjust(this,sim,this.feedback)
      this.count++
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
