"""Observation adapter. No terrain, body height, phase or contact channel."""
import numpy as np
COUNT=4096/(2*np.pi)
def features(goal,angle,speed,amps,gyro):
 def legs(x):return x.reshape(*x.shape[:-1],4,3)
 sign=np.array([[1,1,1],[-1,1,1],[1,1,1],[-1,1,1]])
 v=legs(speed)*sign
 g=np.broadcast_to(gyro[...,None,:],v.shape)
 return np.clip(np.concatenate((legs(np.rint(goal*COUNT)-np.rint(angle*COUNT))*sign/8,
   (legs(angle)*sign-[0,.72,-1.22])*[5,3,5],v*.65,legs(amps)*3,g*1.8),axis=-1),-4,4).astype('f')
class Bus:
 def __init__(self,seed):
  r=self.r=np.random.default_rng(seed)
  self.bias=r.uniform(-.018,.018,12)
  self.scale=r.uniform(.70,1.15,12)
  self.sigma=r.uniform(.008,.039)
  self.encoder=r.uniform(-.65,.65,12)
  self.lag=int(r.integers(0,3))
 def simulate(self,goal,q,v,drive,g):
  # Approximate magnitude from commanded effort plus speed-dependent no-load draw.
  # These calibration ranges and quantization steps are hypotheses.
  r=self.r
  ma=abs(drive)*self.scale+.20*np.minimum(1,abs(v)/4.7124)+self.bias+r.normal(0,self.sigma,v.shape)
  amps=np.maximum(0,np.round(ma/.01)*.01)
  angle=np.rint(q*COUNT+self.encoder+r.normal(0,.33,q.shape))/COUNT
  speed=np.round((v+r.normal(0,.052,v.shape))/.04)*.04
  return features(goal,angle,speed,amps,g+r.normal(0,.015,g.shape))
def data(seed,variant):
 a=np.load(f'samples/{seed}.npy')
 bus=Bus(seed+variant*100000)
 x=bus.simulate(a[:,:12],a[:,12:24],a[:,24:36],a[:,36:48],a[:,48:51])
 t=np.arange(len(a))
 lag=bus.lag+(bus.r.random(len(t))<.045)
 x=x[np.maximum.accumulate(np.maximum(t-lag,0))]
 ix=np.maximum(t[:,None]-np.arange(5),0)
 X=x[ix].transpose(0,2,1,3).reshape(len(t),4,75)
 y=a[:,51:55]
 return X[10:].reshape(-1,75),y[10:].flatten()
