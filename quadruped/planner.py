"""Online fixed-foot planar gait planner. Internal distances in mm, turns in radians."""
from fit import ik,model,m,np,idx,vi,kinds,blur,smoothcorrection,CubicSpline
from pathlib import Path
import time,math,world
from feedback import Balance
from collections import deque
HIP=np.array([[142,120.679],[142,-120.679],[-142,120.679],[-142,-120.679]])
# pair A = FL/RR, B = FR/RL
def rot(ang,v):
 c=np.cos(ang);s=np.sin(ang)
 return np.stack([c*v[...,0]-s*v[...,1],s*v[...,0]+c*v[...,1]],-1)
def inv(M,body,feet,f,yaw,dt=.01):
 feet=feet.copy();feet[:,:,2]-=2.36*f
 feet[:,:,:2]=rot(-yaw[:,None],feet[:,:,:2]-body[:,None,:2])
 local=body.copy();local[:,:2]=0
 q=ik(local,feet,1)
 q[:,:2]=body[:,:2]*.001
 q[:,3]=np.cos(yaw/2);q[:,6]=np.sin(yaw/2)
 vel=np.gradient(q,dt,axis=0)
 v=np.column_stack([vel[:,:3],np.zeros((len(q),3)),vel[:,7:]])
 v[:,5]=np.gradient(yaw,dt)
 a=np.gradient(v,dt,axis=0)
 data=m.MjData(M)
 req=np.zeros_like(v)
 points=np.zeros_like(feet)
 J=np.zeros((len(q),4,3,M.nv))
 ids=[M.geom(k+'toe').id for k in kinds]
 bod=[M.geom_bodyid[o] for o in ids]
 for i in range(len(q)):
  data.qpos[:]=q[i];data.qvel[:]=v[i];data.qacc[:]=a[i]
  m.mj_kinematics(M,data);m.mj_comPos(M,data);m.mj_comVel(M,data)
  m.mj_rne(M,data,1,req[i])
  for j,o in enumerate(bod):
   points[i,j]=data.xpos[o]+data.xmat[o].reshape(3,3)@M.geom_pos[ids[j]]
   points[i,j,2]-=.013
   m.mj_jac(M,data,J[i,j],None,points[i,j],o)
 r=points-q[:,None,:3]
 cop=(f[:,:,None]*r).sum(1)
 req[:,3:5]=rot(yaw,req[:,3:5])
 offset=np.column_stack([req[:,4],-req[:,3]])+cop[:,:2]*req[:,2,None]-cop[:,2,None]*req[:,:2]
 miss=offset/req[:,2,None]*1000
 forces=f[:,:,None]*req[:,None,:3]
 spin=req[:,5]-np.sum(np.cross(r,forces)[:,:,2],axis=1)
 u=r[:,:,:2]-cop[:,None,:2]
 mag=(f*np.sum(u*u,axis=2)).sum(1)
 forces[:,:,:2]+=u[:,:,::-1]*[-1,1]*f[:,:,None]*(spin/mag)[:,None,None]
 tau=(req+M.dof_armature*a+M.dof_damping*v-np.einsum('ijkl,ijk->il',J,forces))[:,vi]
 return q,v,miss,tau
def smooth(u):
 u=np.clip(u,0,1)
 return u**3*(10+u*(6*u-15))
def advance(a,v):
 return a+np.r_[rot(a[2]+v[2]/2,v[:2]),v[2]]
def position(a):
 return rot(a[2],HIP)+a[:2]
class Planner:
 def __init__(self,period=.26,lift=5,width=.87,limits=(200.,72.,.46),reach=52.,ramp=.38,travelshape=.86,tuck=False):
  self.M=model(step=0)
  self.limits=limits;self.reach=reach;self.ramp=ramp;self.travelshape=travelshape;self.period=period;self.lift=lift;self.width=width
  self.adaptive=False;self.steer_ramp=None;self.tuck=tuck;self.fold_lift=10.5;self.fold_at=.60;self.fold_shape=1.18
  self.apex=.50;self.profile=0
  self.poses=[np.zeros(3) for _ in range(6)]
  self.k=0;self.prev=None
  self.delta=np.zeros(3)
  self.height=0.
  self.request_height=0.
  self.generate([0,0,0])
 def generate(self,command):
  T=self.period;dt=.01;n=round(T/dt)
  # Convert body-frame velocity request into a bounded planar increment
  vel=np.asarray(command,dtype=float)
  vel=vel/max(1,np.linalg.norm(vel))
  # Shorten stride when steering or changing height to keep the outside leg within its speed budget.
  steering=min(1.,np.linalg.norm(vel[1:])*2+max(abs(self.request_height),abs(self.height))*.18)
  delta=vel*np.array(self.limits)*T
  delta[0]*=1-.34*steering
  cap=self.reach*(1-.29*steering)
  delta*=1-.20*min(1,abs(self.height)/12)
  delta=delta/max(1,np.max(np.linalg.norm(position(delta)-HIP,axis=1))/cap)
  ramp=self.ramp
  if self.steer_ramp is not None and (np.linalg.norm(self.delta[1:])>.001 or np.linalg.norm(delta[1:])>.001) and np.linalg.norm(delta)>.0001 and np.linalg.norm(self.delta)>.0001:
   ramp=self.steer_ramp
  self.delta=delta=self.delta+(delta-self.delta)*min(1,ramp*self.reach/max(.001,np.max(np.linalg.norm(position(delta-self.delta)-HIP,axis=1))))
  self.poses=self.poses[1:]+[advance(self.poses[-1],delta)]
  poses=list(self.poses)
  for j in range(4):poses.append(advance(poses[-1],delta))
  # Pose 5 is the new landing, centered one beat beyond the current step.
  r=np.arange(-2*n,3*n+1)/n-.90
  centers=np.arange(len(poses))-4
  base=np.stack([np.interp(r,centers,v) for v in np.array(poses).T],1)
  base=blur(base,0.36*n,axis=0)
  feet=np.zeros((len(r),4,3))
  feet[:,:,:2]=position(poses[0])
  w=np.zeros_like(feet[:,:,0])+.25
  for j in range(1,len(poses)-1):
   which=(j+self.k)%2
   pair=[0,3] if which==0 else [1,2]
   ds=r-centers[j]
   u=ds/self.width+.5
   old=position(poses[j-1])[pair];new=position(poses[j+1])[pair]
   distance=np.linalg.norm(new-old,axis=1)
   # Resolve the displacement of this foot pair in its local frame. This keeps
   # the same arc during overlapping plans and fades the tuck through turns.
   mix=0.
   if self.tuck:
    disp=rot(-poses[j][2],new-old)
    mix=smooth((np.min(disp[:,0])-12)/84)*smooth(1-np.max(abs(disp[:,1]))/50)
   width=self.width
   if self.adaptive:
    # Leave more time for weight transfer at high forward speed.
    width=.88+(self.width-.88)*mix
    u=ds/width+.5
   shape=self.travelshape+mix*(self.fold_shape-self.travelshape)
   a=np.clip(u,0,1);travel=(1-shape)*smooth(a)+shape*a*a*(3-2*a)
   feet[:,pair,:2]=feet[:,pair,:2]*(1-travel[:,None,None])+travel[:,None,None]*new
   amount=smooth(np.max(distance)/8)
   rise=np.minimum(a/self.apex,(1-a)/(1-self.apex))
   lift=smooth(rise) if self.profile==0 else (np.sin(.5*np.pi*rise)**2 if self.profile==1 else 16*a*a*(1-a)*(1-a))
   arc=self.lift*lift
   if mix>0:
    fold=np.minimum(a/self.fold_at,(1-a)/(1-self.fold_at))
    arc=(1-mix)*arc+mix*self.fold_lift*np.sin(.5*np.pi*fold)**2
   feet[:,pair,2]+=amount*arc[:,None]
   active=smooth((.5-abs(ds))/(.5-width/2))*amount
   w+=active[:,None]*(np.array([-1,1,1,-1]) if which==0 else np.array([1,-1,-1,1]))*.25
  w=blur(w,.032*n,axis=0)
  yaw=base[:,2]
  body=np.column_stack([base[:,:2]+rot(yaw,np.array([13.,0.])),np.full(len(r),150.)])
  change=np.clip(self.request_height-self.height,-6,6)
  body[:,2]+=self.height+change*smooth((r+.90-.04)/.90)
  self.height+=change
  for i in range(4):
   q,v,miss,tau=inv(self.M,body,feet,w,yaw,dt)
   if i<3:body[:,:2]+=1.16*smoothcorrection(miss,dt)
  vd=v[:,vi]
  ref=q[:,idx]+(tau+.015*np.tanh(vd/.045)+.5*vd)/30
  spline=CubicSpline((np.arange(len(r))-2*n)*dt,ref)
  ticks=np.arange(round(T/.005))*.005+.002
  cmd=spline(ticks)
  if self.prev is not None:
   f=smooth(ticks/(T*.28))[:,None]
   cmd=cmd*f+self.prev*(1-f)
  self.prev=spline(ticks+T)
  self.k+=1
  self.initial=q[2*n].copy()
  self.body=body[2*n:3*n]
  self.ref=q[2*n:3*n]
  self.w=w[2*n:3*n]
  return cmd

class Walker:
 def __init__(self,visual=False,mu=.9,dt=.001,load=0,ground=None,policy="policy.npz",delay=0,gap=0.,gain=30.,noise=None,trim=False,diagnostics=False,**kwargs):
  self.ground=ground or {}
  from support import Support
  self.support=Support(dt,trim)
  self.stationary=10.
  self.long_trot=policy is not None and Path(policy).name=='long.npz'
  if self.ground.get("course")=="rails":
   for k,v in dict(period=.44,lift=14,width=.83,limits=(93.,65.,.40),reach=42.,ramp=.45).items():kwargs.setdefault(k,v)
  elif "seed" in self.ground:
   for k,v in dict(period=.38,lift=10,width=.83,limits=(110.,65.,.4),reach=42.).items():kwargs.setdefault(k,v)
  elif abs(self.ground.get('grade',(0,0))[1])>.1:
   for k,v in dict(period=.36,lift=8,width=.82,limits=(110.,60.,.38),reach=40.).items():kwargs.setdefault(k,v)
  self.M=m.MjModel.from_xml_string(world.xml(pads=diagnostics,mu=mu,mass=load,dt=dt,**self.ground))
  self.d=m.MjData(self.M)
  self.balance=Balance(policy) if policy else None
  if self.balance and self.balance.free:self.long_trot=True
  self.turn_weight=0.
  self.lag=deque(maxlen=delay+1);self.gap=gap;self.gain=gain;self.noise=noise
  if self.ground:kwargs.setdefault("limits",(140.,65.,.40))
  self.planner=Planner(**kwargs);self.planner.M=self.M;self.dt=dt
  if self.balance and self.balance.extra is not None:
   p=self.planner
   p.adaptive=True;p.steer_ramp=.30;p.fold_lift=9.5;p.fold_shape=1.20;p.width=.83
  self.d.qpos[:]=self.planner.initial;self.d.qpos[2]+=.00062+(.007 if self.ground else 0)
  if abs(self.ground.get('grade',(0,0))[1])>.1:
   rot=self.M.geom('ground').quat
   self.d.qpos[3:7]=rot
   m.mju_rotVecQuat(self.d.qpos[:3],self.d.qpos[:3].copy(),rot)
  m.mj_forward(self.M,self.d)
  self.count=round(.005/dt)
  self.last=None;self.steps=0;self.size=round(self.planner.period/dt)
  self.v=np.zeros(3);self.request=np.zeros(3)
  self.idle_since=0;self.idle=False;self.phase=0
  self.request_height=0.
  self.speed=0.;self.clipped=0;self.envelope=0.;self.joint_margin=100
 def set_input(self,forward=0.,strafe=0.,turn=0.,height=0.):
  values=np.array([forward,strafe,turn,height],dtype=float)
  if not np.all(np.isfinite(values)):raise ValueError('Command must be finite')
  self.request=np.clip(values[:3],-1,1)
  self.request_height=float(np.clip(height,-16,5))
  if self.idle and (max(abs(self.request))>.001 or abs(self.request_height-self.planner.height)>.01):
   self.idle=False;self.phase=0

 def step(self):
  i=self.phase%self.size
  if i==0 and self.idle and (np.max(abs(self.request))>.001 or abs(self.request_height-self.planner.height)>.01):self.idle=False
  if i==0 and not self.idle:
   self.planner.request_height=self.request_height
   if np.max(abs(self.request))<.0001 and abs(self.request_height-self.planner.height)<.01:self.idle_since+=1
   else:self.idle_since=0
   # Choose a consistent leading diagonal from rest, irrespective of the idle clock.
   if self.long_trot and self.request[0]>.7 and np.max(np.abs(np.diff(self.planner.poses,axis=0)))<1e-6:
    self.planner.k=1
   cmd=self.planner.generate(self.request)
   cmd=np.round(cmd*(4096/np.pi/2))*(np.pi*2/4096)
   self.cmd=np.vstack([self.last if self.last is not None else cmd[0],cmd])
   self.last=cmd[-1];self.v=self.planner.delta/self.planner.period
   if self.balance and self.balance.extra is not None:
    v=self.v
    # Fade between actors as the planned direction changes.
    self.turn_weight=smooth(v[2]/.45)
    self.turn_weight=max(self.turn_weight,smooth((v[0]-110)/85))
  ix=i//self.count;frac=(i%self.count+1)/self.count
  target=self.cmd[ix]*(1-frac)+self.cmd[ix+1]*frac
  d=self.d
  self.lag.append(target)
  target=self.lag[0]
  if self.balance:
   target=target+self.balance.step(d,self.steps,self.noise[self.steps//10] if self.noise is not None else None,self.cmd[ix],abs(self.request_height)>.01 or self.stationary>self.planner.period*5.5,self.turn_weight)
  if np.any(self.request) or abs(self.planner.height-self.request_height)>.01:self.stationary=0.
  else:self.stationary+=self.dt
  target=target+self.support.step(target+self.support.corr,d.qpos[idx],d.sensordata[3:6],self.stationary>self.planner.period*5.5)
  rate=d.qvel[vi]
  err=target-d.qpos[idx]
  if self.gap:err-=np.clip(err,-self.gap,self.gap)
  tor=err*self.gain-.5*rate
  mx=np.clip(2.94*(1-np.abs(rate)/4.712389),0.,1.6)
  d.ctrl[:]=np.clip(tor,-np.where(rate<0,mx,1.6),np.where(rate>0,mx,1.6))
  self.clipped+=int(np.any(np.abs(tor-d.ctrl)>1e-6))
  self.envelope=max(self.envelope,float(np.max(np.abs(rate)/4.712389+np.where(d.ctrl*rate>0,np.abs(d.ctrl)/2.94,0))))
  limits=self.M.jnt_range[vi-5]
  self.joint_margin=min(self.joint_margin,np.min(np.minimum(d.qpos[idx]-limits[:,0],limits[:,1]-d.qpos[idx])))
  m.mj_step(self.M,d);self.steps+=1
  if hasattr(self.support,'observe') and (self.steps-1)%self.support.every==0:
   self.support.observe(target,d.qpos[idx],d.qvel[vi],d.ctrl,d.sensordata[3:6])
  self.speed+=(math.hypot(*d.qvel[:2])*1000-self.speed)*self.dt/.16
  self.phase+=1
  if self.phase%self.size==0 and self.idle_since>=8:self.idle=True
  return target







def terrain_walker(scene,seed,trim=True,diagnostics=False):
 import tracks
 kw=dict(policy='fluid.npz',period=.36,reach=72.,lift=5.5,width=.86,tuck=True,limits=(200.,72.,.70)) if scene==2 else {}
 w=Walker(ground=tracks.terrain(scene,seed),trim=trim,diagnostics=diagnostics,**kw)
 w.scene=scene
 return w

