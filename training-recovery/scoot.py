from wall import *
def pose(h,k,r=.55):return [r,h,k,-r,h,k]

def train(dir,seed):
 rng=np.random.default_rng(seed);a=pose(-.52,-2.05);b=pose(1.565,-.005);c=pose(.5,-.55)
 base=np.array([[330,*a],[560,*c],[860,*b],[1080,*c],[1410,*a]],float)
 if dir==0:base[:,1:]=[c,b,pose(1.56,-1.8),c,b]
 if dir==1:base[:,1:]=[a,c,a,c,a]
 if dir==2:base[:,1:]=[pose(-.52,-2.05),pose(1.56,-.01),a,b,a]
 def gen(pop):
  v=pop.reshape(len(pop),5,7)
  p=np.tile(base,(len(pop),1,1))
  p[:,:,0]=np.clip(np.diff(base[:,0],prepend=0)+v[:,:,0]*70,70,450).round().cumsum(1)
  p[:,:,1:]=np.clip(p[:,:,1:]+v[:,:,1:]*np.tile([.65,1.,1.1],2),np.tile([-.556,-.522,-2.057],2),np.tile([.556,1.568,-.002],2))
  return p
 es=cma.CMAEvolutionStrategy(np.zeros(35),.65,dict(seed=seed,popsize=16,verbose=-9));best=-1e5
 for g in range(60):
  pv=np.array(es.ask());ii=rng.choice([0,2,5,12,36,38,43,55,58,60,64,71],3,replace=False)
  w,a,b,c=x[ii,3:7].T
  axes=[np.c_[1-2*(b*b+c*c),2*(a*b+w*c)],np.c_[2*(a*b+w*c),2*(b*b+c*c)-1],np.c_[2*(a*b-w*c),1-2*(a*a+c*c)]]
  ps=gen(pv);y,_=evaluate(ii,ps,1810)
  new=com(y[:,:,10:].reshape(-1,37)).reshape(len(ii),len(pv),2)
  delta=new-com(x[ii])[:,None,:]
  gain=(delta*axes[dir][:,None,:]).sum(2)*1000
  score=(gain-.25*np.linalg.norm(delta*1000,axis=2)-.2*np.maximum(0,y[:,:,3]-4)**2).mean(0)
  es.tell(pv,(-score).tolist())
  j=score.argmax()
  if score[j]>best:
   best=score[j];P(f'scoot{dir}.json').write_text(json.dumps(ps[j].tolist()))
  if g%8==0:print(dir,g,round(best,1),gain[:,j].astype(int),flush=True)
for dir in [2,0,1]:train(dir,1719+dir)
