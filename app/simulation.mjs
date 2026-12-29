import {sample,createDrives} from './motors.mjs';
import {Recovery} from './recovery.mjs';
import {Hind} from './hind.mjs';
import {world,clip} from './world.mjs';
import {Planner} from './planner.mjs';
import {Balance,Support} from './policies.mjs';
import nets from './nets.json' with {type:'json'};
import {joint} from './servo.mjs';
const neutral=[0,0,0,0],rad=180/Math.PI;
const smooth=u=>(u=clip(u,0,1),u*u*u*(10+u*(6*u-15)));
const nonzero=c=>c[0]!==0||c[1]!==0||c[2]!==0;
const norm=c=>Math.max(Math.abs(c[0]),Math.abs(c[1]),Math.abs(c[2]));
function same(a,b){return a.every((x,i)=>x===b[i])}
function vec(){return new Float64Array(12)}
function heading(q){return rad*Math.atan2(2*(q[3]*q[6]+q[4]*q[5]),1-2*(q[5]**2+q[6]**2))}
function snapshot(p){return {delta:p.delta,poses:p.poses,k:p.k,prev:p.prev,height:p.height}}
export class Simulation {
  constructor(mj,scene=2,seed=427,{planner=Planner,motorSeed=0,substeps=4}={}){
    this.Planner=planner;this.motorSeed=motorSeed;this.substeps=substeps;
    this.mj=mj;this.seed=seed;this.policy=this.trim=true;this.revision=0;
    this.target=vec();this.angle=vec();this.velocity=vec();this.adjusted=vec();
    this.gyro=new Float64Array(3);this.reset(scene);
  }
  dispose(){
    if(this.launchData){for(const d of this.launchData)d.delete();this.launchData=null}
    if(this.M){this.p.dispose();this.d.delete();if(this.M!==this.nominal)this.nominal.delete();this.M.delete();this.M=null}
  }
  reset(scene=this.scene,drop=0,rig=!!drop){
    this.trail=false;this.dispose();this.override=false;this.recovery=null;this.upright=false;this.hind=null;
    const profile=this.motorSeed?sample(this.motorSeed):null;
    Object.assign(this,world(this.mj,scene,this.seed,rig,profile,this.substeps));
    const {M,d,mj}=this;this.scene=scene;this.revision++;
    const p=this.p=new this.Planner(mj,this.nominal,scene);
    this.toes=p.toes.map(t=>t.id);
    this.balance=new Balance(nets,scene);this.balance.on=this.policy;
    this.filter=null;this.shaping=nets.shaping?.[this.scene===2?0:1];
    this.support=new Support(nets);this.support.trim=this.trim;
    d.qpos.set(p.initial);
    // The 30 mm feet retain their old centers. Raise the chassis 2 mm to clear the larger tread.
    d.qpos[2]+=.002+.00062+(scene===2?0:.007);
    if(scene===1){
      const w=M.geom_quat[0],x=M.geom_quat[1],q=d.qpos;
      q.set(M.geom_quat.subarray(0,4),3);
      const y=q[1],z=q[2];q[1]=(1-2*x*x)*y-2*w*x*z;q[2]=2*w*x*y+(1-2*x*x)*z;
    }
    if(drop){
      // Explicit new test fixture only. Recovery never writes the free joint.
      const a=drop*(Math.PI-.2);
      d.qpos.set(rig?[0,.193*Math.sin(a),.184-.193*Math.cos(a),Math.cos(a/2),Math.sin(a/2),0,0]:[0,0,.377,0,1,0,0]);
      if(!rig&&scene!==2){
        // Release above the actual obstacles, outside the smooth launch patch.
        d.qpos.set([[.52,0,.48],[0,0,.48],null,[.52,0,.48],[.43,0,.48],[.14,0,.62]][scene])
      }
      this.recovery=new Recovery(this,true);
    }
    this.drives=profile?createDrives(this,profile,this.substeps):null;
    mj.mj_forward(M,d);
    this.size=Math.round(p.period*1000);this.recheck=p.quick?95:-1;
    this.idle=this.edge=this.paused=this.demo=false;
    this.turnWeight=this.turnspeed=this.speed=this.clipped=this.phase=this.steps=this.idleSince=this.pushUntil=0;
    this.stationary=10000;this.last=this.pending=null;this.input=this.request=neutral;
    this.center=[.012+(drop?d.qpos[0]:0),0,.095];this.peakTilt=0;
    this.captureViews();
  }
  // Forecast with nominal motors. The auxiliary shafts and delayed
  // command queues remain in the live plant.
  preview(){
    const {mj,nominal:M,d:src}=this,d=this.p.data;
    if(M===this.M)mj.mj_copyState(M,src,d,mj.mjtState.mjSTATE_INTEGRATION.value);
    else{
      mj.mj_resetData(M,d);d.time=src.time;
      for(const field of ['qpos','qvel','qacc_warmstart','ctrl','xfrc_applied','qfrc_applied']){
        d[field].set(src[field].subarray(0,d[field].length));
      }
    }
    return {mj,M,d};
  }
  captureViews(){
    const d=this.d;
    this.views={qpos:d.qpos,qvel:d.qvel,sensordata:d.sensordata,ctrl:d.ctrl,xfrc:d.xfrc_applied};
  }
  setInput(cmd){
    this.request=cmd;
    if((cmd[2]&&this.p.quick&&this.idleSince>=4)||(this.idle&&(norm(cmd)>.001||Math.abs(cmd[3]-this.p.height)>.01))){
      this.phase=0;this.idle=false;
    }
  }
  // Keep a short tap queued until the next landing or pre-lift revision.
  manual(cmd){
    if(this.upright||this.recovery){this.input=cmd;return}
    if(cmd.some(Boolean))this.demo=false;
    if(!this.paused&&!this.edge&&!same(cmd,this.input)&&cmd.some(Boolean))
      this.pending=[cmd[0],cmd[1],cmd[2]||this.pending?.[2]||0,cmd[3]];
    this.input=cmd;
    if(!this.demo&&!this.paused)this.setInput(cmd);
  }
  action(op,value,...args){
    if(this.trail&&(['stop','hind','recover','push'].includes(op)||(op==='input'&&(value||args.some(Boolean))))){
      this.trail=false
      this.manual(neutral)
    }
    if((this.upright||this.recovery)&&['policy','trim'].includes(op))return;

    switch(op){
      case 'motors':
        this.motorSeed=this.motorSeed?0:427;
        this.reset(this.scene,0,this.terrain.rig);break;
      case 'resample':
        if(this.motorSeed){
          this.motorSeed=1+((Math.imul(this.motorSeed,1664525)+1013904223)>>>0)%99999;
          this.reset(this.scene,0,this.terrain.rig);
        }
        break;
      case 'rig':this.reset(this.scene,0,!this.terrain.rig);break;
      case 'bellyTest':this.reset(this.scene,1,false);break;
      case 'rollTest':
        this.dropSide=value||-(this.dropSide||-1);
        this.reset(2,this.dropSide);break;
      case 'recover':
        if(this.recovery?.active){this.action('stop');break}
        if(this.edge)break;
        if(!this.recovery){
          if(this.hind&&!this.hind.lost&&this.d.xmat[17]>.2){this.hind.want=false;break}
          if(!this.hind&&this.d.xmat[17]>.9)break;
          this.fallen();
        }
        this.override=false;this.recovery.start();break;
      case 'hind':
        if(this.recovery)break;
        if(this.edge)break;
        if(this.hind){this.hind.want=!this.hind.want;break}
        this.demo=false;this.pending=null;this.upright=true;this.idle=false;
        this.hind=new Hind(this);break;
      case 'input':if(this.trail)break;this.manual([value,args[0],args[1],args[2]*(args[2]>0?5:16)]);break;
      case 'scene':this.seed=427;this.reset(value,0,this.terrain.rig);break;
      case 'next':this.seed=427;this.reset((this.scene+1)%6,0,this.terrain.rig);break;
      case 'trail':
        if(this.trail){this.action('stop');break}
        if([2,3,4].includes(this.scene)){this.reset(this.scene,0,false);this.trail=true}
        break;
      case 'shuffle':this.seed=(this.seed*1664525+1013904223)%100000;this.reset(this.scene===4?4:3,0,this.terrain.rig);break;
      case 'reset':this.reset();break;
      case 'demo':if(this.demo){this.action('stop');this.paused=false}else{this.reset(this.scene,0,this.terrain.rig);this.demo=true}break;
      case 'pause':this.paused=!this.paused;this.pending=null;this.manual(neutral);break;
      case 'stop':
        this.demo=false;this.pending=null;this.manual(neutral);
        if(this.recovery){
          // Return control without moving the body. Do not immediately re-enter
          // the fall handler if the operator wants to drive while overturned.
          this.override=true;
          this.resume(this.recovery);
        }
        break;
      case 'push':this.pushUntil=this.steps+50;break;
      case 'policy':this.balance.on=this.policy=!this.policy;break;
      case 'trim':this.support.trim=this.trim=!this.trim;if(!this.trim)this.support.command=0;break;
    }
  }
  plan(i,revised){
    const p=this.p,c=this.request,old=this.cmd;
    if(revised){Object.assign(p,this.saved.pose);this.last=this.saved.last;this.idleSince=this.saved.idle}
    if(p.quick)this.saved={pose:snapshot(p),last:this.last,idle:this.idleSince,turn:c[2]};
    p.request_height=c[3];
    this.idleSince=norm(c)<.0001&&Math.abs(p.height-p.request_height)<.01?this.idleSince+1:0;
    if(p.quick&&c[0]>.7&&p.poses.every((v,k,a)=>!k||v.every((x,j)=>Math.abs(x-a[k-1][j])<1e-6)))p.k=1;
    // Give the feet one transfer step after a single hard steering tap in a sprint.
    // Preserve sustained arcs, joystick corrections and turns from a standstill.
    const a=p.poses;
    const settle=p.quick&&c[0]>.8&&!c[1]&&!c[2]&&Math.abs(a[5][2]-a[4][2])>.1&&
      Math.abs(a[4][2]-a[3][2])<.001&&Math.hypot(a[4][0]-a[3][0],a[4][1]-a[3][1])>60;
    const rows=p.generate([settle ? .75 : c[0],c[1],c[2]]);
    if(!this.views.qpos.length)this.captureViews();
    for(const row of rows)for(let j=0;j<12;j++)row[j]=Math.round(row[j]*(4096/Math.PI/2))*(Math.PI*2/4096);
    const all=this.cmd=[this.last||rows[0],...rows];this.last=rows[rows.length-1];
    if(revised){
      for(let k=0;k<all.length;k++){
        const mix=smooth((k*5-i)/(c[2]?110:130));
        if(mix===1)break;
        const r=all[k],b=old[k],out=all[k]=vec();
        for(let j=0;j<12;j++)out[j]=mix*r[j]+(1-mix)*b[j];
      }
    }
    if(p.quick)this.turnWeight=Math.max(smooth(p.delta[2]/p.period/.45),smooth((p.delta[0]/p.period-110)/85));
  }
  // Only the slalom demo uses simulated localization. Steer toward the
  // center of each corridor with normal commands, preserving actuator limits.
  slalom(row){
    const leg=this.route.indexOf(row),[x,y]=row.cmd;
    if(!x&&!y)return neutral;
    const center=this.d.subtree_com,h=heading(this.d.qpos)/rad;
    const turn=clip(-2.1*h,-.22,.22);
    if(x){
      const lane=leg===4?-.232:.232;
      return [x,clip((lane-center[4])*10-2*h,-.26,.26),turn,0];
    }
    const lane=leg===1?0:leg===3?.71:1.43;
    return [clip((lane-center[3])*4+.45*h*y,-.14,.14),y,turn,0];
  }
  fallen(){
    this.trail=false;
    this.recovery=new Recovery(this);
    this.upright=this.idle=this.demo=false;
    this.pending=this.hind=null;
  }
  resume(g){
    // Restart the gait planner only. Keep the body, contacts, clock and momentum.
    this.p.dispose();this.p=new this.Planner(this.mj,this.nominal,this.scene);this.captureViews();
    this.balance=new Balance(nets,this.scene);this.balance.on=this.policy;
    this.filter=null;this.shaping=nets.shaping?.[this.scene===2?0:1];
    this.support=new Support(nets);this.support.trim=this.trim;
    this.phase=this.idleSince=this.turnWeight=this.stationary=0;
    this.pending=this.last=this.hind=this.recovery=null;this.upright=false;
    this.target.set(g.u);this.setInput(this.input);
    if(g.want)this.action('hind');
  }
  step(){
    // The terrain demo dispatches ordinary controls. A driver can take over at any point.
    if(this.trail){
      if(this.steps===950){
        this.trail=false;this.action('hind');this.trail=true
        this.manual([1,0,0,0])
      }
      if(this.scene===2&&this.steps===5350)this.manual(neutral)
      if(this.steps===(this.scene===2?7050:16175)){
        this.trail=false;this.manual(neutral)
        if(this.hind)this.hind.want=false
      }
    }
    if(!this.views.qpos.length)this.captureViews();
    this.views.xfrc[7]=this.steps<this.pushUntil?45:0;
    if(this.recovery){
      const recovery=this.recovery;
      recovery.step(this);
      this.speed+=(Math.hypot(...this.d.qvel.subarray(0,2))*1000-this.speed)/160;
      this.turnspeed+=(this.d.qvel[5]*rad-this.turnspeed)/90;
      if(recovery.done)this.resume(recovery);
      return;
    }
    if(this.hind){
      const g=this.hind,com=this.d.subtree_com;
      const x=com[3],y=com[4],yaw=g.heading;
      this.idle=false;g.step(this);
      const now=this.d.subtree_com;
      g.vx=((g.vx||0)*220+1e6*(now[3]-x))/221;g.vy=((g.vy||0)*220+1e6*(now[4]-y))/221;
      this.speed=Math.hypot(g.vx,g.vy);
      this.turnspeed+=(1e3*rad*Math.sin(g.heading-yaw)-this.turnspeed)/140;
      if(g.done)this.resume(g);
      else if(g.count>=1200&&!g.desc){
        const lost=Math.abs(g.pitch-1.098)>.65||Math.abs(this.d.xmat[16])>.68;
        g.lost=lost?(g.lost||0)+1:0;
        if(g.lost>90)this.fallen();
      }
      return;
    }
    let i=this.phase%this.size;
    if(this.demo){
      if(this.steps>=this.end){this.demo=false;this.input=neutral;this.setInput(neutral)}
      else if(this.steps%10===0){
        const row=this.route.find(k=>this.steps<k.until);
        this.input=this.scene===5?this.slalom(row):row.cmd;
        this.setInput(this.input);
      }
    }else if(i===0||i===this.recheck&&this.pending?.[2]){
      this.setInput(this.pending||this.input);
      if(!i)this.pending=null;
    }
    i=this.phase%this.size;
    const c=this.request,p=this.p;
    let revised=false;
    if(i===this.recheck&&!this.idle){
      const keep=!c[2]&&Math.abs(this.saved.pose.delta[2])<.001;
      revised=Math.abs(this.saved.turn-c[2])>.1&&!keep;
    }
    if((i===0||revised)&&!this.idle)this.plan(i,revised);
    const ix=Math.floor(i/5),t=(i%5)/5,row=this.cmd[ix],next=this.cmd[ix+1];
    const {views:v,target,adjusted,angle,velocity,gyro,support}=this;
    const b=this.balance.step(this.drives?this.drives.feedback(v):v,this.steps,row,Math.abs(c[3])>.01||this.stationary>this.size*5.5,this.turnWeight);
    this.stationary=nonzero(c)||Math.abs(p.height-p.request_height)>.01?0:this.stationary+1;
    for(let k=0;k<12;k++){
      target[k]=(1-t)*row[k]+t*next[k]+b[k];
      angle[k]=v.qpos[joint[k]];adjusted[k]=target[k]+support.corr[k];
    }
    for(let k=0;k<3;k++)gyro[k]=v.sensordata[k+3];
    const trim=support.step(adjusted,angle,gyro,this.stationary>this.size*5.5);
    // The fitted command filters smooth changes at support transfers.
    if(!this.filter)this.filter=Float64Array.from(target)
    let clipped=false;
    for(let k=0;k<12;k++){
      target[k]+=trim[k];
      const a=this.shaping?.[k%3]||0;
      this.filter[k]+=(target[k]-this.filter[k])/(1+a)
      if(this.policy&&a>0)target[k]=this.filter[k]
      if(this.drives)continue;
      const rate=v.qvel[joint[k]-1],torque=30*(target[k]-angle[k])-.5*rate;
      const limit=clip(2.94*(1-Math.abs(rate)/4.712389),0,1.6);
      v.ctrl[k]=clip(torque,rate<0?-limit:-1.6,rate>0?limit:1.6);
      if(Math.abs(torque-v.ctrl[k])>1e-6)clipped=true;
    }
    if(this.drives)clipped=this.drives.step(target);
    else this.mj.mj_step(this.M,this.d);
    if(clipped)this.clipped++;
    if(this.steps%10===0){
      for(let k=0;k<12;k++){angle[k]=v.qpos[joint[k]];velocity[k]=v.qvel[joint[k]-1]}
      for(let k=0;k<3;k++)gyro[k]=v.sensordata[k+3];
      support.observe(target,angle,velocity,v.ctrl,gyro);
    }
    this.steps++;this.phase++;
    this.speed+=(Math.hypot(v.qvel[0],v.qvel[1])*1000-this.speed)/160;
    this.turnspeed+=(v.qvel[5]*rad-this.turnspeed)/90;
    this.peakTilt=Math.max(this.peakTilt,Math.hypot(v.qpos[4],v.qpos[5]));
    if(this.phase%this.size===0&&this.idleSince>=8)this.idle=true;
    if(this.d.xmat[17]>.9)this.override=false;
    if(!this.override&&this.d.xmat[17]<.65)this.fallen();
    if(revised&&!this.demo){this.pending=null;this.setInput(this.input)}

  }
  tick(count){
    if(this.paused||this.edge)return;
    if(!this.demo&&!this.hind&&!this.recovery)this.setInput(this.input);
    for(let i=0;i<count&&!this.edge;i++){
      this.step();
      if(this.scene===0||this.scene===3){
        const c=this.d.subtree_com;
        if(Math.max(Math.abs(c[3]),Math.abs(c[4]))>1.75)this.edge=true;
      }
    }
    if(!this.views.qpos.length)this.captureViews();
    const q=this.views.qpos;
    if(this.upright||this.recovery){
      const com=this.d.subtree_com;
      for(let i=0;i<2;i++)this.center[i]+=(com[3+i]+(i===0?.022:0)-this.center[i])*(1-Math.exp(-count/130));
      this.center[2]+=(com[5]-.018-this.center[2])*(1-Math.exp(-count/140));
      return;
    }
    for(let i=0;i<2;i++)this.center[i]+=(q[i]-this.center[i])*(1-Math.exp(-count/140));
    this.center[2]=.095+this.center[1]*this.terrain.grade;
    if(!Number.isFinite(q[2]))throw Error('Invalid robot position. Reset the simulation.');
  }
  footContacts(){
    const hits=[0,0,0,0],{M,d}=this,list=d.contact;
    try{
      for(let i=0;i<d.ncon;i++){
        const contact=list.get(i),[a,b]=contact.geom;
        contact.delete();
        const j=this.toes.indexOf(M.geom_bodyid[a]===0?b:M.geom_bodyid[b]===0?a:-1);
        if(j>=0)hits[j]=1;
      }
    }finally{list.delete()}
    return hits;
  }
  state(){
    if(!this.views.qpos.length)this.captureViews();
    const q=this.views.qpos;
    const g=this.hind,ct=this.upright||this.recovery?this.footContacts():null;
    const stage=this.recovery?.stage||g?.stage||'Manual';
    return {motors:this.drives?.state||null,trail:this.trail,rig:this.terrain.rig,fallen:!!this.recovery,recovering:!!this.recovery?.active,want:!!g?.want,upright:this.upright,lift:this.upright?this.hind.lift:0,stage,travel:g?.travel||0,scene:this.scene,seed:this.seed,revision:this.revision,t:this.steps*.001,demo:this.demo,end:this.end*.001,
      paused:this.paused,edge:this.edge,cmd:this.input,policy:this.policy,trim:this.trim,contact:ct||Array.from(this.support.prob),
      loaded:ct||Array.from(this.support.loaded),heading:g?g.heading*rad:heading(q),height:this.d.site_xpos[2]*1000,
      tilt:2*rad*Math.asin(Math.min(1,Math.hypot(q[4],q[5]))),yaw:this.turnspeed,speed:this.speed,clip:this.clipped};
  }
}
