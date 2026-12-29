from tip import *
tag=sys.argv[2];n=int(sys.argv[3]);seed=int(sys.argv[4]);start=int(sys.argv[5]);sign=int(sys.argv[6])
z=np.load('fixedD.npy')
prior=np.concatenate((pack(np.load('tipB.npy')).repeat(171,axis=0)[:1080],pack(z).repeat(165,axis=0)))[:start]
x1=simulate(x,np.tile(prior,[1,1,2]),stride=start)[0,-1]
def test(g):
 poses=pack(g.reshape(-1,7,6))
 u=np.tile(poses.repeat(n,axis=1),[1,1,2])
 y=simulate(x1,np.concatenate((u,np.tile(stance,[len(u),290,1])),1))
 up,r,q=tilt(y)
 a=np.arctan2(r*sign,-up)
 rate=np.max(-sign*y[:,:,22],axis=1)
 score=1.7*np.max(1+up,axis=1)+np.max(a,axis=1)+.012*rate+.2*np.mean(1+up,axis=1)+.9*(1+up[:,-1])
 return -score,np.c_[np.max(a,axis=1),rate,np.max(1+up,axis=1),up[:,-1]]
p0=pack(np.resize(z[(start-1080)//165:],(7,6)))
best=train(test,p0,84,.16 if seed%2==0 else .46,tag,28,seed)
