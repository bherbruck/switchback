import numpy as np,json,ctypes as C,time,os,sys,cma,mujoco,glob
from pathlib import Path as P
handle=os.add_dll_directory(str(P(mujoco.__file__).parent))
lib=C.CDLL(str(P('dynamic.dll').resolve()))
I=C.c_int;V=C.c_void_p
lib.start.argtypes=[I,C.c_char_p];lib.evals.argtypes=[I]*4+[V]*5;lib.evals.restype=None
files=sorted(P('env').glob('*.xml'));lookup={f.stem:i for i,f in enumerate(files)}
for i,f in enumerate(files):assert lib.start(i,str(f).encode())==19
def load(n):return json.load(open(n+'.json'))
rows=[r for f in sorted(glob.glob('states0-*.json')) for r in json.load(open(f))]
assert len(rows)==90, 'Generate the five training files with set 0 and size 18 first'
env=np.array([lookup[r['tag']] for r in rows],np.int32)
x=np.array([r['x'] for r in rows]);ori=np.array([r['ori'] for r in rows])
belly=np.array(load('../app/belly'));stance=np.array(load('../app/down')['stance'])
def expand(y):return np.concatenate((y[:,:,:1],y[:,:,1:],y[:,:,1:]),2)
def mirror(y):
 a=y.copy()
 for j in range(1,a.shape[-1],6):
  a[...,j:j+6]=y[...,j:j+6][...,[3,4,5,0,1,2]]*[-1,1,1,-1,1,1]
 return a
def evaluate(ids,plans,T,stride=0,X=x,end=True):
 plans=np.array(plans,dtype=float);ids=np.atleast_1d(ids)
 if plans.ndim==2:plans=plans[None]
 if plans.shape[2]==7:plans=expand(plans)
 if end:plans=np.concatenate([plans,np.tile(np.r_[T+1,stance],(len(plans),1,1))],1)
 n=len(ids)*len(plans);w=np.tile(plans,(len(ids),1,1));idx=np.repeat(ids,len(plans))
 a=np.ascontiguousarray(X[idx]);e=env[idx].copy();o=np.empty((n,47));trace=np.empty((n,T//stride if stride else 0,6))
 lib.evals(n,T,stride,w.shape[1],*[r.ctypes.data for r in (a,e,w,o,trace)])
 return o.reshape(len(ids),len(plans),47),trace.reshape(len(ids),len(plans),-1,6)
