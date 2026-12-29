from wall import *
def train(seed):
 rng=np.random.default_rng(seed)
 base=np.array(load('scoot2'))
 base=np.r_[base,base[0:2]+[1160,0,0,0,0,0,0]]
 def gen(pop):
  v=pop.reshape(len(pop),7,7)
  p=np.tile(base,(len(pop),1,1))
  p[:,:,0]=np.clip(np.diff(base[:,0],prepend=0)+v[:,:,0]*85,75,425).round().cumsum(1)
  p[:,:,1:]=np.clip(p[:,:,1:]+v[:,:,1:]*np.tile([.62,1.,1.1],2),np.tile([-.556,-.522,-2.057],2),np.tile([.556,1.568,-.002],2))
  return p
 es=cma.CMAEvolutionStrategy(np.zeros(49),.79,dict(seed=seed,popsize=16,verbose=-9));best=-1e5
 ii=ids[dist(com(x[ids]))<.235];initial=dist(com(x[ii]))
 bank=[]
 for g in range(90):
  pv=np.array(es.ask());subset=rng.choice(len(ii),4,replace=False)
  ps=gen(pv)
  def run(ps,sub):
   y,_=evaluate(ii[sub],ps,2090)
   new=dist(com(y[:,:,10:].reshape(-1,37))).reshape(len(sub),len(ps))
   gain=(np.minimum(new,.33)-initial[sub,None])*1000
   score=(gain-.25*np.maximum(0,y[:,:,3]-5)**2).mean(0)
   return score,new
  score,new=run(ps,subset)
  es.tell(pv,(-score).tolist())
  if g%3==0:
   options=[ps[score.argmax()],gen(es.mean[None])[0]]
   f,new=run(options,np.arange(len(ii)))
   j=f.argmax()
   if f[j]>best:
    best=f[j];P('pushaway.json').write_text(json.dumps(options[j].tolist()))
   bank.append(options[j]);P('away.json').write_text(json.dumps(np.array(bank).tolist()))
   print(g,round(best,1),round(f[j],1),(new[:,j]*1000).astype(int),flush=True)
train(722)
