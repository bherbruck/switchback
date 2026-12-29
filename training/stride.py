import walk
from walk import *
v=.115
def score2(x):
 T=2280
 a=params(x)
 y=roll(x,T,v)
 L=theta(y)
 p=y[:,:,80];z=y[:,:,50];t=np.arange(1,T//10+1)*.01
 dist=y[:,:,48]-y[:,0:1,48];goal=v*np.maximum(0,t-.18)
 vel=y[:,:,81]
 dx=dist-goal;lost=(np.abs(p)>.58)|(np.abs(y[:,:,85])>.57)|(z<.15)
 cost=(np.minimum(1,(p/.16)**2)*2+np.minimum(1,(dx/.04)**2)*2.2+np.minimum(1,(z-.263)**2*500)+np.minimum(1,((vel-v)/.18)**2)+np.minimum(1,abs(y[:,:,84])**2*10)+np.minimum(1,abs(y[:,:,85])**2*15)+lost*5+y[:,:,79].clip(0,1)*2)
 cost+=.018*y[:,:,77]+.04*y[:,:,78]+np.mean(np.maximum(abs(y[:,:,idx+22])-4.3,0)**2,axis=2)*.02
 cost-=.40*np.minimum(1,np.maximum(0,np.abs(y[:,:,59]-y[:,:,62])/.009))
 cost+=.006*np.sum((y[:,:,idx+22])**2,axis=2)
 total=cost.mean(1)+.005*np.mean(x**2,axis=1)+110*(a[:,0]-.152)**2
 return total,np.array([dist[:,-1],p[:,-1],y[:,-1,84],a[:,0],y[:,:,77].sum(1),np.abs(y[:,:,59]-y[:,:,62]).mean(1)]).T
if __name__=='__main__':
 x=np.load('walk.npy');x[0]=-.78
 best=train(score2,x,230,.21,'stride',48,53)
 show(roll(best[None],2800,v)[0])
