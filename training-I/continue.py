from tip import *
tag=sys.argv[2];n=int(sys.argv[3]);seed=int(sys.argv[4]);start=int(sys.argv[5]);sign=int(sys.argv[6])
z=np.load('tipB.npy'); prior=pack(z).repeat(171,axis=0)[:start]
x1=simulate(x,np.tile(prior,[1,1,2]),stride=start)[0,-1]
def test(g):
 poses=pack(g.reshape(-1,9,6))
 u=np.tile(poses.repeat(n,axis=1),[1,1,2])
 y=simulate(x1,np.concatenate((u,np.tile(stance,[len(u),250,1])),1))
 up,r,q=tilt(y)
 a=np.arctan2(r*sign,-up)
 rate=np.max(-sign*y[:,:,22],axis=1)
 score=1.7*np.max(1+up,axis=1)+np.max(a,axis=1)+.017*rate+.14*np.mean(a,axis=1)+.35*(1+up[:,-1])
 return -score,np.c_[np.max(a,axis=1),rate,np.max(1+up,axis=1),up[:,-1]]
p0=np.tile(stance[:6],(9,1)) if seed%2==0 else np.resize(z[5:],(9,6))
best=train(test,p0,90,.56,tag,28,seed)
