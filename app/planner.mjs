// S8 online diagonal-pair foot planner. Millimetres, radians and seconds.
// Uses a scratch MjData for inverse dynamics, separate from the live world.
const {sin,cos,atan2,sqrt,acos,abs,min,max,hypot,round,tanh}=Math;
const zero=n=>new Float64Array(n);
const rows=(n,m)=>Array.from({length:n},()=>zero(m));
const clip=(x,a=0,b=1)=>min(b,max(a,x));
const smooth=x=>(x=clip(x),x*x*x*(10+x*(6*x-15)));
const hx=[142,142,-142,-142], hy=[120.679,-120.679,120.679,-120.679];
const PAIRS=[[0,3],[1,2]];
function advance([x,y,a],[u,v,t]) {
 const c=cos(a+t/2),s=sin(a+t/2);
 return [x+c*u-s*v,y+s*u+c*v,a+t];
}
function pos([x,y,a]) {
 const c=cos(a),s=sin(a);
 return hx.map((h,j)=>[x+c*h-s*hy[j],y+s*h+c*hy[j]]);
}
function maxTravel(d){
 const xy=pos(d);let r=0;
 for(let j=0;j<4;j++)r=max(r,hypot(xy[j][0]-hx[j],xy[j][1]-hy[j]));
 return r;
}
// Unit-area Gaussian with reflection at the half-sample boundary.
function blur(values,sigma){
 const n=values.length,m=values[0].length,L=round(4*sigma),kernel=zero(L+1);
 let sum=1;kernel[0]=1;
 for(let j=1;j<=L;j++){kernel[j]=Math.exp(-.5*j*j/(sigma*sigma));sum+=2*kernel[j]}
 for(let j=0;j<=L;j++)kernel[j]/=sum;
 const out=rows(n,m);
 for(let i=0;i<n;i++){
  let row=out[i];
  for(let k=0;k<m;k++)row[k]=values[i][k]*kernel[0];
  for(let j=L;j>0;j--){
   const lo=values[i<j?j-i-1:i-j],hi=values[i+j>=n?2*n-1-i-j:i+j];
   for(let k=0;k<m;k++)row[k]+=(lo[k]+hi[k])*kernel[j];
  }
 }
 return out;
}
// Solve (I + 140 D'D) displacement = support error using tridiagonal elimination.
function correct(body,err,mult){
 const n=err.length;
 for(let i=0;i<n;i++){
  const f=1/((i===0||i===n-1?141:281)-(i?140*mult[i-1]:0));
  mult[i]=140*f;
  for(let j=0;j<2;j++)err[i][j]=(err[i][j]+(i?140*err[i-1][j]:0))*f;
 }
 for(let i=n-1;i>=0;i--)for(let j=0;j<2;j++){
  if(i<n-1)err[i][j]+=mult[i]*err[i+1][j];
  body[i][j]+=1.16*err[i][j];
 }
}
// Uniform not-a-knot cubic spline. Only evaluate the current and next beat.
function sample(ref,n){
 const N=ref.length, m=rows(N,12),upper=zero(N);
 for(let i=1;i<N-1;i++){
  const end=i===1||i===N-2;
  const f=end?1:1/(4-upper[i-1]);
  upper[i]=end?0:f;
  for(let j=0;j<12;j++){
   const diff=ref[i+1][j]-2*ref[i][j]+ref[i-1][j];
   m[i][j]=end?diff:(6*diff-m[i-1][j])*f;
  }
 }
 for(let i=N-3;i>1;i--)for(let j=0;j<12;j++)m[i][j]-=upper[i]*m[i+1][j];
 const out=rows(4*n,12);
 for(let k=0;k<out.length;k++){
  const i=2*n+(k>>1), b=(k&1)?.7:.2, a=1-b;
  for(let j=0;j<12;j++)out[k][j]=a*ref[i][j]+b*ref[i+1][j]+((a*a*a-a)*m[i][j]+(b*b*b-b)*m[i+1][j])/6;
 }
 return out;
}
function inverseIK(q,xyz,yaw,feet,weights){
 const c=cos(yaw),s=sin(yaw);
 q[0]=xyz[0]*.001;q[1]=xyz[1]*.001;q[2]=xyz[2]*.001-.182;
 q[3]=cos(yaw/2);q[6]=sin(yaw/2);
 for(let j=0;j<4;j++){
  const u=feet[3*j]-xyz[0],v=feet[3*j+1]-xyz[1],side=(j&1)?-1:1;
  const x=c*u+s*v-hx[j],y=-s*u+c*v-54*side;
  const h=xyz[2]-feet[3*j+2]+2.36*weights[j],w=67.75*side;
  let dx=x,dy=y,hip,pitch,knee;
  for(let k=0;k<4;k++){
   const z=sqrt(dy*dy+h*h-w*w);
   knee=-acos(clip((dx*dx+z*z-86*86-96*96)/(2*86*96),-.999,.999));
   pitch=atan2(-dx,z)-atan2(96*sin(knee),86+96*cos(knee));
   hip=atan2(dy,h)-atan2(w,z);
   dx=x+15*(pitch+knee+.52);dy=y-15*hip;
  }
  q[7+3*j]=hip;q[8+3*j]=pitch;q[9+3*j]=knee;
 }
}
const settings=[
 [.26,5,.87,52,140,65,.4],
 [.36,8,.82,40,110,60,.38],
 [.36,5.5,.83,72,200,72,.7],
 [.38,10,.83,42,110,65,.4],
 [.44,14,.83,42,93,65,.4],
 [.26,5,.87,52,140,65,.4]
];
export class Planner {
 constructor(mj,M,scene){
  this.mj=mj;this.M=M;
  [this.period,this.lift,this.width,this.reach,...this.limits]=settings[scene];
  this.ramp=scene===4?.45:.38;
  this.quick=scene===2;
  this.k=0;this.prev=null;this.height=0;this.request_height=0;
  this.delta=[0,0,0];this.poses=Array.from({length:6},()=>[0,0,0]);
  this.data=new mj.MjData(M);
  this.req=new mj.DoubleBuffer(M.nv);this.jac=new mj.DoubleBuffer(3*M.nv);
  this.toes=['FL','FR','RL','RR'].map(code=>{
   const g=M.geom(code+'toe'),id=g.id;
   g.delete();
   return {id,body:M.geom_bodyid[id],local:M.geom_pos.slice(id*3,id*3+3)};
  });
  this.n=round(this.period*100);const size=5*this.n+1;
  this.q=rows(size,M.nq);this.v=rows(size,M.nv);this.acc=rows(size,M.nv);
  this.err=rows(size,2);this.mult=zero(size);
  this.generate([0,0,0]);
 }
 dispose(){this.data.delete();this.req.delete();this.jac.delete()}
 increment(command){
  const [x,y,t]=command, T=this.period,old=this.delta;
  const norm=max(1,hypot(x,y,t));
  const h=max(abs(this.request_height),abs(this.height));
  const steer=min(1,hypot(y,t)*2/norm+h*.18);
  let d=this.limits.map((v,k)=>command[k]/norm*v*T*(1-.20*min(1,abs(this.height)/12)));
  d[0]*=1-.34*steer;
  const f=max(1,maxTravel(d)/(this.reach*(1-.29*steer)));
  d=d.map(a=>a/f);
  let ramp=this.ramp;
  if(this.quick){
   if((hypot(old[1],old[2])>.001||hypot(d[1],d[2])>.001)&&hypot(...old)>.0001&&hypot(...d)>.0001)ramp=.30;
   if(h<.001){
    // Additional reach is available on level ground. Fade the lateral
    // speed gain out while turning to protect the outside hip servo.
    const cruise=200+4*max(0,x)*(1-abs(y));
    // Limit the first loaded step from rest before widening the arc.
    const forward=max(0,x)*(1-abs(y))*smooth(maxTravel(old)/24);
    const strafe=72+12*(1-abs(t));
    if(abs(t)>.00001){
     const turn=t*(.87-(.87-.58)*min(1,hypot(x,y*.65))+.05*forward);
     d=[x*(cruise*(1-abs(t))+96*abs(t))*T,y*strafe*T,turn*T];
     const cap=(cruise*(1-abs(t))+(186+12*forward)*abs(t)-abs(y)*35)*T;
     const scale=min(1,cap/max(.001,maxTravel(d)));
     d=d.map(a=>a*scale);
    }else if(abs(y)>.00001){
     d[1]*=strafe/this.limits[1];
     const scale=min(1,this.reach*(1-.29*steer)/max(.001,maxTravel(d)));
     d=d.map(a=>a*scale);
    }else if(x>0)d[0]=x*cruise*T;
    if(abs(t)>.00001||abs(old[2])>.00001)ramp=1.19;
   }
   d[0]=max(d[0],-140*T);
  }
  const diff=d.map((u,i)=>u-old[i]), k=min(1,ramp*this.reach/max(.001,maxTravel(diff)));
  return old.map((u,i)=>u+k*diff[i]);
 }

 // Build inverse dynamics references. The first three passes only need support
 // error. Compute the foot Jacobians once on the final corrected pass.
 solve(body,feet,weight,yaw,ref){
  const {mj,M,data,q,v,acc,err}=this,N=q.length;
  for(let i=0;i<N;i++)inverseIK(q[i],body[i],yaw[i],feet[i],weight[i]);
  for(let i=0;i<N;i++){
   const p=max(0,i-1),s=min(N-1,i+1),dt=(s-p)*.01;
   for(let j=0;j<M.nv;j++){
    const k=j<3?j:j+1;
    v[i][j]=j===5?(yaw[s]-yaw[p])/dt:(j===3||j===4?0:(q[s][k]-q[p][k])/dt);
   }
  }
  const xpos=data.xpos,xmat=data.xmat,qp=data.qpos,qv=data.qvel,qa=data.qacc;
  const req=this.req.GetView(),J=this.jac.GetView(),points=Array.from({length:4},()=>[0,0,0]);
  const arm=M.dof_armature,damping=M.dof_damping,nv=M.nv;
  for(let i=0;i<N;i++){
   const p=max(0,i-1),s=min(N-1,i+1),dt=(s-p)*.01;
   const a=acc[i],u=v[i],z=q[i],w=weight[i];
   for(let j=0;j<nv;j++)a[j]=(v[s][j]-v[p][j])/dt;
   qp.set(z);qv.set(u);qa.set(a);
   mj.mj_kinematics(M,data);mj.mj_comPos(M,data);mj.mj_comVel(M,data);
   mj.mj_rne(M,data,1,this.req);
   let cx=0,cy=0,cz=0;
   for(let j=0;j<4;j++){
    const {body:b,local:l}=this.toes[j],pt=points[j];
    for(let k=0;k<3;k++){
     const m=9*b+3*k;
     pt[k]=xpos[3*b+k]+xmat[m]*l[0]+xmat[m+1]*l[1]+xmat[m+2]*l[2];
    }
    pt[2]-=.015;
    cx+=(pt[0]-z[0])*w[j];cy+=(pt[1]-z[1])*w[j];cz+=(pt[2]-z[2])*w[j];
   }
   const fx=req[0],fy=req[1],fz=req[2];
   if(!ref){
    const c=cos(yaw[i]),si=sin(yaw[i]);
    err[i][0]=(si*req[3]+c*req[4]+cx*fz-cz*fx)/fz*1000;
    err[i][1]=(-c*req[3]+si*req[4]+cy*fz-cz*fy)/fz*1000;
    continue;
   }
   let mag=0;
   for(let j=0;j<4;j++){
    const dx=points[j][0]-z[0]-cx,dy=points[j][1]-z[1]-cy;
    mag+=w[j]*(dx*dx+dy*dy);
   }
   const spin=(req[5]-cx*fy+cy*fx)/mag;
   for(let j=0;j<4;j++){
    const pt=points[j],dx=pt[0]-z[0]-cx,dy=pt[1]-z[1]-cy;
    const tx=w[j]*(fx-dy*spin),ty=w[j]*(fy+dx*spin),tz=w[j]*fz;
    mj.mj_jac(M,data,this.jac,null,pt,this.toes[j].body);
    // The only motor columns coupled to this foot belong to its own leg.
    for(let k=0;k<3;k++){
     const ix=6+3*j+k;
     const tau=req[ix]+arm[ix]*a[ix]+damping[ix]*u[ix]-(J[ix]*tx+J[ix+nv]*ty+J[ix+2*nv]*tz);
     ref[i][3*j+k]=z[ix+1]+(tau+.015*tanh(u[ix]/.045)+.5*u[ix])/30;
    }
   }
  }
  if(!ref)correct(body,err,this.mult);
 }
 generate(command){
  const delta=this.increment(command),{n,period:T}=this,N=5*n+1;
  this.delta=delta;
  this.poses=this.poses.slice(1);
  const poses=this.poses;
  poses.push(advance(poses[4],delta));
  const plan=poses.slice();
  for(let k=0;k<4;k++)plan.push(advance(plan[plan.length-1],delta));
  const grid=zero(N),path=rows(N,3),feet=rows(N,12),weights=rows(N,4);
  const locations=plan.map(pos);
  for(let i=0;i<N;i++){
   const r=(i-2*n)/n-.90;
   grid[i]=r;
   const b=Math.floor(r+4),t=r+4-b;
   for(let k=0;k<3;k++)path[i][k]=plan[b][k]+t*(plan[b+1][k]-plan[b][k]);
   for(let j=0;j<4;j++){
    feet[i][3*j]=locations[0][j][0];feet[i][3*j+1]=locations[0][j][1];
    weights[i][j]=.25;
   }
  }
  const base=blur(path,.36*n);
  for(let j=1;j<plan.length-1;j++){
   const which=(j+this.k)&1,pair=PAIRS[which],old=locations[j-1],next=locations[j+1];
   let width=this.width,shape=.86,mix=0,maxDist=0,minX=Infinity,maxY=0;
   const c=cos(plan[j][2]),s=sin(plan[j][2]);
   for(const k of pair){
    const dx=next[k][0]-old[k][0],dy=next[k][1]-old[k][1];
    maxDist=max(maxDist,hypot(dx,dy));minX=min(minX,c*dx+s*dy);maxY=max(maxY,abs(-s*dx+c*dy));
   }
   if(this.quick){
    mix=smooth((minX-12)/84)*smooth(1-maxY/50);
    width=.88+(width-.88)*mix;
    shape+=mix*(1.20-shape);
    const yf=smooth(abs(plan[j+1][2]-plan[j-1][2])/(T*.8));
    // Allow slightly more load-transfer time when turning into a forward stride.
    const travel=c*(plan[j+1][0]-plan[j-1][0])+s*(plan[j+1][1]-plan[j-1][1]);
    width+=yf*(.90-.01*smooth(travel/32)-width);shape+=yf*(1.22-shape);
   }
   const amount=smooth(maxDist/8);
   for(let i=0;i<N;i++){
    const ds=grid[i]-(j-4),t=clip(ds/width+.5);
    if(ds<=-.5)continue;
    const travel=(1-shape)*smooth(t)+shape*t*t*(3-2*t);
    let arc=this.lift*smooth(min(2*t,2*(1-t)));
    if(mix>0){
     const fold=min(t/.60,(1-t)/.40);
     const wave=sin(.5*Math.PI*fold);
     arc=(1-mix)*arc+mix*8.5*wave*wave;
    }
    const w=smooth((.5-abs(ds))/(.5-width/2))*amount*.25*(which?1:-1);
    weights[i][0]+=w;weights[i][1]-=w;weights[i][2]-=w;weights[i][3]+=w;
    for(const k of pair){
     const row=feet[i],m=3*k;
     row[m]=row[m]*(1-travel)+travel*next[k][0];
     row[m+1]=row[m+1]*(1-travel)+travel*next[k][1];
     row[m+2]+=amount*arc;
    }
   }
  }
  const w=blur(weights,.032*n),body=rows(N,3),yaw=zero(N);
  const change=clip(this.request_height-this.height,-6,6);
  for(let i=0;i<N;i++){
   yaw[i]=base[i][2];
   body[i][0]=base[i][0]+13*cos(yaw[i]);
   body[i][1]=base[i][1]+13*sin(yaw[i]);
   body[i][2]=150+this.height+change*smooth((grid[i]+.90-.04)/.90);
  }
  this.height+=change;
  const ref=rows(N,12);
  for(let k=0;k<4;k++)this.solve(body,feet,w,yaw,k===3?ref:null);
  const ticks=sample(ref,n);
  const cmd=ticks.slice(0,2*n);
  if(this.prev){
   for(let j=0;j<cmd.length;j++){
    const f=smooth((j*.005+.002)/(T*.28));
    if(f===1)break;
    for(let k=0;k<12;k++)cmd[j][k]=cmd[j][k]*f+this.prev[j][k]*(1-f);
   }
  }
  this.prev=ticks.slice(2*n);
  this.k++;
  this.initial=this.q[2*n].slice();
  return cmd;
 }
}
