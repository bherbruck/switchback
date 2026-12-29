from tipG import *
import depth
tag=sys.argv[2];sigma=float(sys.argv[3]);seed=int(sys.argv[4]);initial=sys.argv[5]
r0=np.array(json.load(open(initial+'.json')))
x1=simulate(x,np.tile(np.repeat(r0[:5,1:],np.diff(np.r_[0,r0[:5,0]]).astype(int),axis=0),[1,1,2]),stride=855)[0,-1]
def gen(g):
 r=np.tile(r0,(len(g),1,1))
 if seed%2==0:r[:,5:13,0]+=np.round(g.reshape(-1,8)*12)
 else:r[:,5:13,1:]=pack(r[:,5:13,1:]+g.reshape(-1,8,6)*.12)
 return r
def test(g):
 poses=gen(g)
 u=np.array([np.repeat(z[5:,1:],np.diff(z[4:,0]).astype(int),axis=0)for z in poses])
 y=simulate(x1,np.concatenate((np.tile(u,[1,1,2]),np.tile(stance,[len(u),475,1])),1))
 up,r,q=tilt(y)
 score=1.7*np.max(1+up,axis=1)+np.mean(1+up,axis=1)+.24*np.mean(r,axis=1)+1.5*(1+up[:,-1])-.001*np.mean(g*g,axis=1)
 score-=.008*np.maximum(depth.penetration-3,0)**2
 return -score,np.c_[np.max(up,axis=1),np.mean(up,axis=1),up[:,-1],depth.penetration]
p0=np.zeros(8 if seed%2==0 else 48)
best=train(test,p0,30,sigma,tag,28,seed)
Path(tag+'.json').write_text(json.dumps(gen(best[None])[0].tolist()))
