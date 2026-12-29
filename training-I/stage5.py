from prior import *
tag=sys.argv[2];n=int(sys.argv[3]);seed=int(sys.argv[4]);start=int(sys.argv[5]);sign=int(sys.argv[6])
pre=prior()[:start]
x1=simulate(x,np.tile(pre,[1,1,2]),stride=start)[0,-1]
def test(g):
 poses=pack(g.reshape(-1,6,6))
 u=np.tile(poses.repeat(n,axis=1),[1,1,2])
 y=simulate(x1,np.concatenate((u,np.tile(stance,[len(u),650,1])),1))
 up,r,q=tilt(y)
 score=np.max(1+up,axis=1)+.6*np.mean(1+up,axis=1)+2*(1+up[:,-1])-.01*np.mean(y[:,-30:,22]**2,1)
 return -score,np.c_[np.max(up,axis=1),np.mean(up,axis=1),up[:,-1]]
p0=np.tile(stance[:6],(6,1)) if seed%2==0 else np.array(json.load(open('roll.json')))
best=train(test,p0,48,.5,tag,28,seed)
