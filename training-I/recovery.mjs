import belly from './belly.json' with {type:'json'}
import down from './down.json' with {type:'json'}
import roll from './roll.json' with {type:'json'}
import {clip} from './world.mjs'
import {servoStep,joint} from './servo.mjs'

// Support the joints at their measured angles while the body finishes falling.
// Only an explicit recovery request starts a movement.
export class Recovery {
  constructor(sim,drop=false){
    this.u=drop?Float64Array.from(down.stance):Float64Array.from(joint,(j,k)=>clip(sim.d.qpos[j],[-.55,-.52,-2.055][k%3],[.55,1.568,-.005][k%3]))
    this.active=false
    this.stage='Fallen'
  }
  start(){
    if(this.active)return
    this.active=true
    this.stage='Gathering'
    this.entry=this.u.slice(); this.settle=this.entry.some((x,j)=>Math.abs(x-down.stance[j])>.02)?1650:1050
    this.t=0
    this.stable=0
    this.rollTime=this.tipTime=0
    this.belly=false
    this.fold=this.u[1]>1.25&&this.u[4]>1.25&&this.u[2]>-.7
  }
  step(s){
    const R=s.d.xmat
    if(this.active){
      this.t++
      // Gather the feet under the hips. Give the roll hoops time to settle
      // onto a side before choosing the direction from gravity in body axes.
      const w=Math.min(1,this.t/850),b=w*w*(3-2*w)
      for(let k=0;k<12;k++)this.u[k]=this.entry[k]*(1-b)+down.stance[k]*b
      if(this.fold&&this.t<850){
        // Curl long, outstretched front legs before loading them.
        const a=clip(this.t/370,0,1),c=clip((this.t-370)/480,0,1)
        for(const j of [2,5])this.u[j]=(1-c)*(this.entry[j]*(1-a)-1.98*a)+c*down.stance[j]
      }
      // On a nose or tail stand, one end and the hoops form a tripod.
      // Reach past the low end with one leg to pivot onto a side.
      if(s.terrain.rig&&!this.tipTime&&!this.rollTime&&this.t>=920&&R[17]<-.15&&Math.abs(R[15])>.66){
        this.tipTime=this.t
        this.nose=R[15]<0
      }
      const ready=this.tipTime?this.tipTime+1340:this.settle
      if(this.tipTime&&this.t-this.tipTime<550){
        this.stage='Tipping'
        if(this.nose)this.u.set([-.54,-.50,-1.5],0)
        else this.u.set([.54,1.56,-.015],6)
      }
      // The bare chassis can settle flat on its lid. The side roll alone
      // cannot clear the corners. Build momentum first with the learned swing.
      if(!s.terrain.rig&&!this.rollTime&&this.t>=ready&&R[17]<-.97&&Math.abs(s.d.qvel[3])<.08){
        this.rollTime=this.t
        this.belly=true
      }
      if(!this.rollTime&&this.t>ready&&R[17]<.5&&
          (Math.abs(s.d.qvel[3])<.14&&Math.abs(R[16])>.5||this.t>=ready+550)){
        this.side=R[16]<0?-1:1
        this.rollTime=this.t
      }
      // The hoop rig needs a slightly faster push to clear the balance point.
      const interval=s.terrain.rig?(this.side<0?123:148):165
      const elapsed=this.t-this.rollTime
      if(this.belly&&elapsed<belly[belly.length-1][0]){
        const row=belly.find(r=>elapsed<r[0])
        this.stage=elapsed<1550?'Rocking':'Rolling'
        for(let j=0;j<12;j++)this.u[j]=row[1+j%6]
      }else if(this.rollTime&&elapsed<roll.length*interval){
        this.stage='Rolling'
        const row=roll[Math.floor(elapsed/interval)]
        for(let j=0;j<12;j++){
          const i=this.side===1?j%6:(j+3)%6
          this.u[j]=row[i]*(j%3===0?this.side:1)
        }
      }else if(this.t>850&&(!this.tipTime||this.t-this.tipTime>=550)){
        this.stage=R[17]>.5?'Standing':'Bracing'
        const v=s.d.qvel
        const quiet=R[17]>.9&&Math.hypot(v[3],v[4],v[5])<.65&&Math.abs(v[2])<.12
        this.stable=quiet?this.stable+1:0
        if(this.stable>=100&&s.footContacts().reduce((a,b)=>a+b)>=2)this.done=true
        if(!this.done&&(this.rollTime?elapsed>(this.belly?4650:2200):this.t>ready+1500)){
          this.active=false
          this.stage='Try again'
        }
      }
    }
    servoStep(s,this.u)
  }
}
