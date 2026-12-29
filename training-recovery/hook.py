from native import *
from search import alter,quality
def learn():
 data=load('late');print('examples',len(data),flush=True)
 ids=np.array([d[0] for d in data]);s=np.array([d[1] for d in data])
 X=np.array([d[2] for d in data])
 base=belly[10:].copy();base[:,0]-=1600
 rng=np.random.default_rng(1541)
 def run(plans,indices):
  a=expand(np.array(plans))
  a=np.concatenate([a,np.tile(np.r_[2250,stance],(len(a),1,1))],1)
  w=np.stack([mirror(a) if s[i] else a for i in indices])
  n=len(a)*len(indices)
  o=np.empty((n,47));z=np.empty(0)
  state=np.repeat(X[indices],len(a),0);e=np.repeat(env[ids[indices]],len(a))
  lib.evals(n,1600,0,w.shape[2],*[r.ctypes.data for r in (state,e,w,o,z)])
  y=o.reshape(len(indices),len(a),47)
  return quality(y),y
 pool=np.arange(len(X))[::5];f,y=run([base],pool)
 print('initial',np.mean(y[:,:,2]>.89),flush=True)
 es=cma.CMAEvolutionStrategy(np.zeros(len(base)*7),.26,dict(seed=907,popsize=16,verbose=-9))
 best=-100;bank=[]
 for g in range(115):
  pop=np.array(es.ask());plans=alter(base,pop,0,len(base),28)
  group=rng.choice(len(X),7,replace=False)
  f,y=run(plans,group);fit=f.mean(0)
  es.tell(pop,(-fit).tolist())
  if g%6==0:
   pair=[plans[fit.argmax()],alter(base,es.mean[None],0,len(base),28)[0]]
   val,y=run(pair,pool)
   score=val.mean(0)+2*(y[:,:,2]>.89).mean(0)
   j=score.argmax()
   if score[j]>best:
    best=score[j];P('hook.json').write_text(json.dumps(pair[j].tolist()))
   bank.append(pair[j])
   P('hooks.json').write_text(json.dumps(np.array(bank).tolist()))
   print(g,round(best,2),np.round(score,2),np.round((y[:,:,2]>.89).mean(0),3),flush=True)
if __name__=='__main__':learn()
