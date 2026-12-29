from clean import *
from walk import params
gait=np.load('stride.npy')
def judge(x):
 u=smooth(x);y=simulate(initial[:45],u,5);z=y[:,1::2]
 w=roll(np.broadcast_to(gait,(len(x),44)),660,.115,start=y[:,-1,:45])
 p=w[:,:,80];dist=w[:,:,48]-y[:,-1:,48]
 cost=.65*riseLoss(x,z,u)
 air=np.minimum(y[:,172:,59],y[:,172:,62]).max(1)-.013
 rate=abs(y[:,:,idx+22])
 speed=np.max(rate,axis=(1,2))
 margin=-np.min(y[:,:,idx[2::3]],axis=(1,2))
 excess=np.maximum(0,rate-4.55)
 cost+=.05*np.sum(np.diff(x*sc,n=2,axis=1)**2,(1,2))+.00033*y[:,:,77].sum(1)+.0006*y[:,:,78].sum(1)
 cost+=np.minimum(14,p**2*30+(w[:,:,81]-.115)**2*20+w[:,:,84]**2*8+w[:,:,85]**2*5+500*(w[:,:,50]-.264)**2).mean(1)
 cost+=.00055*w[:,:,77].sum(1)+1*np.minimum(w[:,:,79].sum(1),1)
 cost+=np.maximum(0,.012-air)*125+.012*(speed-4.7)**2+.004*np.sum(excess**2,(1,2))+.015*y[:,:,79].sum(1)
 cost+=12*np.maximum(margin-2.025,0)+500*np.maximum(0,.006-y[:,:,76].min(1))+.11*np.maximum(0,speed-4.7)**2+.00018*y[:,:,77].sum(1)
 return cost,np.array([theta(y[:,-1]),p[:,-1],dist[:,-1],y[:,:,77].sum(1),w[:,:,77].sum(1),y[:,:,79].sum(1),air*1000,speed,margin,y[:,:,76].min(1)*1000]).T
if __name__=='__main__':
 x=np.load(sys.argv[1]+'.npy')
 print(judge(x[None]))
 best=train(judge,x,int(sys.argv[4]),float(sys.argv[3]),sys.argv[2],42,159)
 fmt(simulate(initial[:45],smooth(best[None]))[0])

