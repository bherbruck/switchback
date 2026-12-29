from refine import *
from walk import roll
a=np.load('walk.npy')
def riseLoss(x,y,u):
 th=theta(y);r=y[:,-1];p=-y[:,:,27]
 pitch=th[:, -1];z=y[:,:,50];off=y[:,:,48]-.5*(y[:,:,57]+y[:,:,60])
 q=y[:,:,idx]
 cost=8*(pitch-eq[0])**2+.1*p[:,-1]**2+3*(th[:,-13]-eq[0])**2+.45*(th[:,55]-.4)**2
 cost+=100*(r[:,50]-.263)**2+500*((r[:,59]-.013)**2+(r[:,62]-.013)**2)+250*off[:,-1]**2
 cost+=.01*np.sum(r[:,26:29]**2,1)+np.sum((r[:,idx]-eq[1:24][idx])**2,1)+.003*np.sum(r[:,idx+22]**2,1)
 cost+=.015*y[:,:,79].sum(1)+.00009*y[:,:,77].sum(1)+.00023*y[:,:,78].sum(1)
 cost+=.024*np.mean(np.maximum(0,np.abs(np.diff(u,axis=1))*1000-4.)**2,(1,2))+.018*np.sum(np.diff(x*sc,axis=1)**2,(1,2))
 cost+=.004*np.mean(np.sum(y[:,:,idx+22]**2,2),1)+.1*np.mean(np.sum((x*sc)**2,2),1)
 cost+=20*np.max(np.maximum(0,-2.013-q[:,:,2::3]),(1,2))**2+3*np.abs(th[:,:35].min(1))**2
 return cost
def score(x):
 u=gen(x);y=simulate(initial[:45],u)
 w=roll(np.broadcast_to(a,(len(x),44)),1100,start=y[:,-1,:45])
 p=w[:,:,80];dist=w[:,:,48]-y[:,-1:,48]
 cost=riseLoss(x,y,u)
 cost+=np.minimum(12,p**2*30+(w[:,:,81]-.08)**2*20+w[:,:,84]**2*8+w[:,:,85]**2*5+500*(w[:,:,50]-.264)**2).mean(1)
 cost+=.0003*w[:,:,77].sum(1)+1*np.minimum(w[:,:,79].sum(1),1)
 return cost,np.array([theta(y[:,-1]),p[:,-1],dist[:,-1],y[:,:,77].sum(1),w[:,:,77].sum(1),y[:,:,79].sum(1)]).T
if __name__=='__main__':
 x=np.load(sys.argv[1]+'.npy')
 best=train(score,x,int(sys.argv[4]),float(sys.argv[3]),sys.argv[2],40)
 fmt(simulate(initial[:45],gen(best[None]))[0])
