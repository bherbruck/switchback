"""Estimate static support from the existing joint command and encoder channels.
No terrain, contact or torque information enters this estimator.
"""
import numpy as np
class Support:
 def __init__(self,dt,trim=True):
  self.dt=dt;self.every=round(.02/dt);self.i=0
  self.score=np.zeros(4);self.loaded=np.zeros(4,bool);self.wait=np.zeros(4)
  self.trim=trim;self.ready=False;self.samples=0
  self.command=0.;self.height=0.;self.corr=np.zeros(12)
  self.pattern=np.array([1,-1,-1,1])
  self.sign=np.array([-1,1,-1,1])
 def step(self,goal,angles,gyro,stopping):
  if self.i%self.every==0:
   if not stopping:
    self.command=0.;self.ready=False;self.samples=0
   else:
    # Paired roll and knee tracking errors, quantized to 4096 encoder counts.
    count=4096/(2*np.pi)
    error=np.rint(goal*count)-np.rint(angles*count)
    self.score+=.32*(self.wait-self.score)
    self.wait=(error[::3]*self.sign+error[2::3])*.5
    self.samples+=1
    self.ready=self.samples>=10 and np.linalg.norm(gyro)<.4
    self.loaded=np.where(self.loaded,self.score>1.35,self.score>=2.)
    if self.trim and self.ready and self.score.sum()>6.:
     imbalance=-self.score@self.pattern*.25
     if abs(imbalance)>.5:self.command=float(np.clip(self.command+.02*np.clip(2.5*imbalance,-9.,9.),-10.,10.))
  self.i+=1
  self.height+=np.clip(self.command-self.height,-20*self.dt,20*self.dt)
  self.corr[1::3]=-.010*self.height*self.pattern
  self.corr[2::3]=.019*self.height*self.pattern
  return self.corr
