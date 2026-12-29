import os,ctypes as C, numpy as np,sys,time,json
from pathlib import Path
from scipy.interpolate import CubicSpline
import cma
handle=os.add_dll_directory(Path('mjpath.txt').read_text().strip())
p=C.CDLL(str(Path('pool.dll').resolve()))
P=C.c_void_p
p.evals.argtypes=[C.c_int]*3+[P]*3
p.evals.restype=None
NQ,NV=19,18
STATE=NQ+NV
if p.start()!=NQ:raise RuntimeError('Rebuild pool.dll for the fixed-foot robot.xml')
initial=np.array(json.load(open('initial.json')))
idx=np.arange(7,NQ)
assert initial.shape==(STATE+12,)
def simulate(x,u,stride=10):
 n,t,k=u.shape
 if k!=12 or stride<=0:raise ValueError("Expected 12 actuators and positive stride")
 x=np.ascontiguousarray(np.broadcast_to(x,(n,STATE)),dtype='d');u=np.ascontiguousarray(u,dtype='d')
 y=np.empty((n,(t+stride-1)//stride,80))
 p.evals(n,t,stride,*[v.ctypes.data for v in (x,u,y)])
 return y
def theta(y):
 a,b,c,d=y[...,3:7].T if y.ndim==2 else np.moveaxis(y[...,3:7],-1,0)
 return np.arctan2(2*(b*d-a*c),1-2*(b*b+c*c))
def fmt(y):
 print('time ang rate zIMU xCOM zCOM offset headFoot hip knee footZ sat others')
 for i,r in enumerate(y):
  if i%5==4 or i==len(y)-1:
   print((i+1)*10,*(round(v,3) for v in (theta(r),-r[NQ+4],r[47],r[48],r[50],r[48]-.5*(r[57]+r[60]),r[53],r[14],r[15],r[59],r[77],r[79])))
def expand(v):
 return np.stack([v[...,0],v[...,1],v[...,2],-v[...,0],v[...,1],v[...,2],v[...,3],v[...,4],v[...,5],-v[...,3],v[...,4],v[...,5]],axis=-1)
def train(eval,x,steps,sigma,name,population=40,seed=22):
 algo=cma.CMAEvolutionStrategy(x.flatten(),sigma,{'popsize':population,'seed':seed,'verbose':-9,'maxstd':.7})
 best=1e9;start=time.time()
 for i in range(steps):
  a=algo.ask()
  cost,info=eval(np.array(a).reshape(len(a),*x.shape))
  algo.tell(a,cost.tolist())
  b=np.argmin(cost)
  if cost[b]<best:
   best=cost[b];bestx=a[b].reshape(x.shape);stat=info[b];np.save(name,bestx)
  if i%10==0 or i+1==steps:
   print(i,round(time.time()-start,1),round(algo.sigma,3),round(float(best),4),round(float(np.median(cost)),4),np.round(stat,4),flush=True)
 return bestx
