import ctypes as C,numpy as np,json,os,time,sys,cma,mujoco
from pathlib import Path
handle=os.add_dll_directory(str(Path(mujoco.__file__).parent))
dll=C.CDLL(str(Path('dynamic.dll').resolve()));P=C.c_void_p;I=C.c_int
dll.start.argtypes=[I,C.c_char_p];dll.run.argtypes=[I,I,I]+[P]*7;dll.run.restype=None
load=lambda f:json.load(open(f+'.json'))
data=load('data');flat=data[0]
files=list(Path('env').glob('*.xml'));lookup={f.stem:i for i,f in enumerate(files)}
for i,f in enumerate(files):assert dll.start(i,str(f).encode())==19
cfg=load('../app/after-hind');a=np.array(cfg['a']);b=np.array(cfg['bias']);k=np.array(load('../app/steer'))
sc=np.array([.002,.002,.012,.18,.06,.002,.015, .002,.0015,.045,.001,.01,.12,.055, .001,.0015,.001,.021,.009,.001, .0015,.001,.0015,.025,.01, .013,.013,.45,.013,.66])
def sim(w,tags,T=4400,states=None):
 n=len(tags);env=np.repeat(np.array([lookup[t] for t in tags],np.int32),len(w))
 W=np.tile(np.array(w)*sc,(n,1));st=np.repeat(np.array(states if states is not None else [flat['st']]*n),len(w),axis=0)
 out=np.empty((len(env),8))
 dll.run(len(env),T,1800,*[q.ctypes.data for q in [a,b,st,k,W,env,out]])
 return out.reshape(n,len(w),8)
def score(y,T):
 t,x,d,p,r,c,ang,_=y.transpose(2,0,1)
 return 3.3*(1-t/T)+.8*(t<T)+.62*c+np.minimum(2,np.abs(x-.00011*t)/.08)*.34+np.minimum(2,abs(d)/.07)*.18+.17*np.minimum(3.,abs(ang)/.25)
def train():
 rng=np.random.default_rng(464);start=time.time()
 es=cma.CMAEvolutionStrategy(np.zeros(30),.42,dict(popsize=16,seed=818,verbose=-9))
 checks=['3-427','4-427','3-2','4-3','3-4','4-5','3-6','4-7','2-427']
 T0=5900
 def assess(u,g):
  b=sim([u],checks,T0);l=score(b,T0).mean()
  print('Eval',g,round(time.time()-start),round(l,3),b[:,0,0].astype(int),b[:,0,1].round(2),flush=True)
  return float(l)
 best=assess(es.mean,0)
 for g in range(1,81):
  pop=np.array(es.ask());T=3650 if g<=15 else 5200 if g<=45 else 6650
  tags=[str(i)+'-'+str(rng.integers(1,11)) for i in [3,4,3,4]]
  if g%2==0:tags+=[['3-427','4-427'][g%4//2]]
  y=sim(pop,tags,T)
  l=score(y,T).mean(axis=0)+.017*(pop**2).mean(axis=1)
  es.tell(pop,l.tolist())
  print(g,round(time.time()-start,1),round(min(l),3),round(es.sigma,3),tags,flush=True)
  if g%3==0:
   z=assess(es.mean,g);np.save('g'+str(g),es.mean)
   if z<best:
    best=z;Path('gait.json').write_text(json.dumps((es.mean*sc).tolist()))
if __name__=='__main__':train()
