"""No access to MuJoCo contacts or world geometry. Estimates at 100 Hz."""
import numpy as np
from pathlib import Path
from sensing import Bus
class Support:
 def __init__(self,dt,trim=True):
  self.dt=dt;self.every=round(.01/dt);self.i=0
  self.score=np.zeros(4);self.loaded=np.zeros(4,bool);self.prob=np.zeros(4)
  self.trim=trim;self.ready=False;self.samples=0
  self.command=0.;self.height=0.;self.corr=np.zeros(12)
  self.pattern=np.array([1,-1,-1,1])
  self.reset_bus(5847)
  with np.load(Path(__file__).with_name('footnet.npz')) as f:
   self.layers=[(f[f'arr_{i}'],f[f'arr_{i+1}']) for i in (0,2,4)]
 def reset_bus(self,seed):
  self.bus=Bus(seed);self.queue=[];self.hist=[]
 def update(self,x):
  # The same function can take measured packets after conversion with sensing.features.
  self.hist=([x]*5 if not self.hist else [x]+self.hist[:4])
  u=np.concatenate(self.hist,axis=1)
  for i,(w,b) in enumerate(self.layers):
   u=u@w.T+b
   if i<2:u=np.tanh(u)
  self.prob=1/(1+np.exp(-np.clip(u[:,0],-20,20)))
  self.loaded=np.where(self.loaded,self.prob>.35,self.prob>=.65)
  self.score=np.clip(4*u[:,1],0,9)
 def observe(self,target,q,v,drive,gyro):
  if (self.i-1)%self.every:return
  x=self.bus.simulate(target,q,v,drive,gyro)
  self.queue=([x]+self.queue)[:4]
  lag=self.bus.lag+int(self.bus.r.random()<.045)
  self.update(self.queue[min(len(self.queue)-1,lag)])
 def step(self,goal,angles,gyro,stopping):
  if self.i%self.every==0:
   self.samples=self.samples+1 if stopping else 0
   self.ready=self.samples>=20 and np.linalg.norm(gyro)<.4
   if not stopping or not self.trim:self.command=0.
   elif self.ready and self.score.sum()>5:
    diff=-float(self.score@self.pattern)*.25
    # Require a nontrivial load difference before changing the diagonal.
    if abs(diff)>.4:self.command=float(np.clip(self.command+.01*np.clip(2.6*diff,-9.,9.),-10.,10.))
  self.i+=1
  self.height+=np.clip(self.command-self.height,-20*self.dt,20*self.dt)
  self.corr[1::3]=-.010*self.height*self.pattern
  self.corr[2::3]=.019*self.height*self.pattern
  return self.corr
