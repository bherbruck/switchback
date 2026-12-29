from launch import *
from scipy.interpolate import CubicSpline
def gen(pop):
 pop=np.array(pop).reshape(-1,6,6)
 xx=pop*[.027,.052,.057,.027,.052,.057]
 yy=np.stack([xx[:,:,i]*sign for i,sign in [(0,1),(1,1),(2,1),(0,-1),(1,1),(2,1),(3,1),(4,1),(5,1),(3,-1),(4,1),(5,1)]],axis=-1)
 t=np.arange(241,1201)
 return CubicSpline([240,360,480,600,720,840,960,1200],np.pad(yy,((0,0),(1,1),(0,0))),axis=1,bc_type='clamped')(t)
def evaluate_pop(pop,tags,timings,T):
 candidates=(gen(pop)[:,None]+generate(timings)[None]).reshape(-1,960,12)
 y=evaluate(candidates,tags,T)
 l=loss(y,T).reshape(len(tags),len(pop),len(timings))
 val=(.86*l.min(2)+.14*np.minimum(6.,l).mean(2)).mean(0)+.06*(pop**2).mean(1)
 return val,(l.min(2)<3).sum(0)
if __name__=='__main__':
 start=time.time();es=cma.CMAEvolutionStrategy(np.zeros(36),.23,dict(popsize=16,seed=232,verbose=-9))
 rng=np.random.default_rng(318)
 tags=data[:12]
 best=1e4
 for g in range(0,71):
  if g%3==0:
   pop=np.array([es.mean]);v,o=evaluate_pop(pop,tags,[-21,-15,-6,0,9,21,36],840)
   print('Eval',g,round(time.time()-start,1),v,o,flush=True)
   if v[0]<best:
    best=v[0];np.save('launch',es.mean)
  pop=np.array(es.ask())
  group=[tags[i] for i in rng.choice(len(tags),5,replace=False)]
  val,ok=evaluate_pop(pop,group,[-18,0,24],490)
  es.tell(pop,val.tolist())
  print(g,round(time.time()-start,2),round(val.min(),3),ok.max(),flush=True)
