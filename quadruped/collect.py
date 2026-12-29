"""Randomized training and test trajectories. Ground-truth contact is only a label."""
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
from planner import Walker,idx,vi
from encoder import Support as OldSupport

def make(seed,mode='off'):
 r=np.random.default_rng(seed)
 if seed%8<5:ground=dict(seed=seed)
 elif seed%8==5:ground=dict(key=r.uniform(0,400),scale=r.uniform(.5,1.6))
 elif seed%8==6:ground=dict(grade=(0,r.uniform(-.13,.13)))
 else:ground={}
 w=Walker(ground=ground,diagnostics=True,trim=mode!='off',delay=int(r.integers(7)),
          mu=r.uniform(.52,1.15),gain=r.uniform(26,34),gap=r.uniform(0,np.deg2rad(.25)),
          load=r.uniform(0,.1))
 w.M.dof_frictionloss[vi]=r.uniform(.006,.032,12)
 if mode in ('off','encoder'):w.support=OldSupport(.001,mode=='encoder')
 if hasattr(w.support,'reset_bus'):w.support.reset_bus(seed+50000)
 direction=r.choice([-1,1])
 commands=[(r.uniform(.58,1),r.uniform(-.42,.42),r.uniform(-.5,.5),0),
           (r.uniform(-1,.95),direction*r.uniform(.2,.95),r.uniform(-.9,.9),r.uniform(-9,3))]
 if seed%3==0:commands[1]=commands[0]
 return w,commands

def cmd(commands,k):
 return (0,0,0,0) if k<500 or k>=5000 else commands[int(k>=2820)]

def record(seed):
 w,commands=make(seed);d=w.d
 a=[]
 for k in range(8700):
  if k%10==0:w.set_input(*cmd(commands,k))
  if seed%4==2:d.xfrc_applied[1,1]=3.8 if 2120<=k<2160 else 0.
  target=w.step()
  if k%10==0:
   a.append(np.r_[target,d.qpos[idx],d.qvel[vi],d.ctrl,d.sensordata[3:6],d.sensordata[6:10]])
 np.save(Path('samples')/f'{seed}.npy',np.array(a,dtype='f'))
 return seed
if __name__=='__main__':
 Path('samples').mkdir(exist_ok=True)
 with ProcessPoolExecutor(10) as pool:
  for seed in pool.map(record,range(11000,11112)):
   if seed%8==7:print('completed',seed,flush=True)
