from link import *
from scipy.ndimage import gaussian_filter1d
def knots():
 y=simulate(initial[:45],gen(np.load('first.npy')[None]),1)[0]
 q=y[:,idx];v=y[:,idx+22]
 u=gaussian_filter1d(q+v/60+y[:,63:75]/30,12,axis=0)
 s=.5*(u[:,[0,1,2,6,7,8]]+u[:,[3,4,5,9,10,11]]*[-1,1,1,-1,1,1])
 return s[59::60][:-1].copy()/sc
def raw(x):
 c=np.concatenate([initial[None,None,45:].repeat(len(x),axis=0),expand(x*sc),np.broadcast_to(eq[-12:],(len(x),1,12))],axis=1)
 return CubicSpline(np.arange(c.shape[1])*60,c,axis=1,bc_type='clamped')
def smooth(x):
 return raw(x)(np.arange(1200)+1).clip(np.tile([-.52,-.48,-2.02],4),np.tile([.52,1.54,-.025],4))
def loss(x):
 u=smooth(x);y=simulate(initial[:45],u)
 w=roll(np.broadcast_to(a,(len(x),44)),730,start=y[:,-1,:45])
 p=w[:,:,80];dist=w[:,:,48]-y[:,-1:,48]
 cost=riseLoss(x,y,u)
 cost+=.02*np.sum(np.diff(x*sc,n=2,axis=1)**2,(1,2))+.00035*y[:,:,77].sum(1)+.0002*y[:,:,78].sum(1)
 cost+=np.minimum(14,p**2*30+(w[:,:,81]-.08)**2*20+w[:,:,84]**2*8+w[:,:,85]**2*5+500*(w[:,:,50]-.264)**2).mean(1)
 cost+=.00045*w[:,:,77].sum(1)+1*np.minimum(w[:,:,79].sum(1),1)
 cost+=np.maximum(0,.006-np.minimum(y[:,75:,59],y[:,75:,62]).max(1)+.013)*60
 return cost,np.array([theta(y[:,-1]),p[:,-1],dist[:,-1],y[:,:,77].sum(1),w[:,:,77].sum(1),y[:,:,79].sum(1)]).T
if __name__=='__main__':
 x=knots() if len(sys.argv)<2 else np.load(sys.argv[1]+'.npy')
 print(loss(x[None]))
 best=train(loss,x,185,.019 if len(sys.argv)<2 else .006,sys.argv[2] if len(sys.argv)>1 else 'clean',36,123)
 fmt(simulate(initial[:45],smooth(best[None]))[0])
