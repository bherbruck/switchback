"""Numpy inference for attitude and optional common extension rate. No Torch dependency for driving."""
import numpy as np
from pathlib import Path
class Balance:
 def __init__(self,weights):
  params=np.load(weights,allow_pickle=False)
  self.layers=[(params[f'arr_{i}'],params[f'arr_{i+1}']) for i in [0,2,4]]
  self.free=self.layers[0][0].shape[1]==18
  self.leg=self.rate=0.
  self.action=np.zeros(3 if self.free else 2)
  self.blend=0.;self.block=0.;self.drift=0.
  self.extra=None
  if self.free:self.block=2.5
  if Path(weights).name=='fluid.npz':
   with np.load(Path(weights).with_name('swing.npz')) as ex:
    self.extra=[(ex[f'arr_{i}'],ex[f'arr_{i+1}']) for i in [0,2,4]]
  self.state=np.zeros(2)
  self.on=True
  self.correction=np.zeros(12)
 def step(self,d,step,noise=None,ref=None,manual=False,steer=0.):
  if step%10==0:
   w,x,y,z=d.qpos[3:7]
   gyro=d.sensordata[3:5]
   a,b,c,f=d.qvel[8:21:4]
   # Gravity projection stands in for a fused attitude estimate.
   obs=np.array([60*(w*x+y*z),60*(w*y-x*z),1.6*gyro[0],1.6*gyro[1],
                 *self.state,.11*(a-b+c-f),.11*(a+b-c-f)],np.float32)
   if self.layers[0][0].shape[1]>=16:
    packet=ref.reshape(4,3)[:,1:]
    obs=np.r_[obs,((packet-[.72,-1.22])*[3,6]).flatten()].astype(np.float32)
   if self.free:obs=np.r_[obs,self.leg/8,self.rate].astype(np.float32)
   if noise is not None:obs[:4]+=noise
   u=np.clip(obs,-4,4)
   for i,(weight,bias) in enumerate(self.layers):
    u=weight@u+bias
    if i<2:u=np.tanh(u)
   if self.extra is not None:
    self.blend+=.065*(float(steer)-self.blend)
    v=np.clip(obs,-4,4)
    for i,(weight,bias) in enumerate(self.extra):
     v=weight@v+bias
     if i<2:v=np.tanh(v)
    u=self.blend*u+(1.-self.blend)*v
   self.action[:]=np.clip(u,-1,1) if self.on else 0
  self.state+=.008*(self.action[:2]-self.state)
  if self.free:
   # Remove DC bias from the velocity command. Pause the integrator in manual and idle.
   self.rate+=.025*((self.action[2] if not manual else 0.)-self.rate)
   if self.block:
    # Reject a persistent velocity bias, retaining extension chosen at rest.
    self.drift+=(self.rate-self.drift)*(.001/self.block) if not manual else 0.
   if not manual:self.leg=min(6.,max(-12.,self.leg+.036*(self.rate-self.drift)))
  r,p=self.state
  # Signed length corrections mapped to pitch and knee radians.
  for leg,val in enumerate((r-p,-r-p,r+p,-r+p)):
   self.correction[leg*3+1]=-.060*val-.010*self.leg
   self.correction[leg*3+2]= .114*val+.019*self.leg
  return self.correction

