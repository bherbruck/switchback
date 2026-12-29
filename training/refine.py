from rise import *
eq=np.load('eq.npy')
sc=np.array([.45,1,1,.4,1,1])
def gen(x):
 c=np.concatenate([initial[None,None,45:].repeat(len(x),axis=0),expand(x*sc),np.broadcast_to(eq[-12:],(len(x),2,12))],axis=1)
 return CubicSpline(np.arange(c.shape[1])*120,c,axis=1,bc_type='clamped')(np.arange((c.shape[1]-1)*120)+1).clip(np.tile([-.52,-.48,-2.02],4),np.tile([.52,1.54,-.025],4))
def score(x):
 u=gen(x);y=simulate(initial[:45],u)
 th=theta(y);r=y[:,-1];a=th[:,-1];pitch=-y[:,:,27];z=y[:,:,50];off=y[:,:,48]-.5*(y[:,:,57]+y[:,:,60])
 credit=np.maximum(0,th[:,40:]-1.3)
 # learn to reach the inverted stance with little residual kinetic energy
 cost=25*(a-eq[0])**2+2*(pitch[:,-1]**2)+10*(th[:,-13]-eq[0])**2+2*(th[:,55]-.4)**2
 cost+=100*(r[:,50]-.263)**2+1200*((r[:,59]-.013)**2+(r[:,62]-.013)**2)+300*off[:,-1]**2
 cost+=.15*np.sum(r[:,26:29]**2,1)+1.*np.sum((r[:,idx]-eq[1:24][idx])**2,1)+.01*np.sum(r[:,idx+22]**2,1)
 cost+=1*np.mean(credit**2,1)+.004*y[:,:,79].sum(1)+.00008*y[:,:,77].sum(1)+.00015*y[:,:,78].sum(1)
 cost+=.04*np.mean(np.maximum(0,np.abs(np.diff(u,axis=1))*1000-4.)**2,(1,2))+.007*np.sum(np.diff(x*sc,axis=1)**2,(1,2))
 cost+=.02*np.mean(np.sum(y[:,:,idx+22]**2,2),1)
 cost+=.2*np.mean(np.sum((x*sc)**2,2),1)
 return cost,np.array([a,pitch[:,-1],r[:,50],off[:,-1],y[:,:,77].sum(1),y[:,:,79].sum(1)]).T
if __name__=='__main__':
 x=np.load('rise.npy')
 best=train(score,x,220,.09,'refine',48)
 fmt(simulate(initial[:45],gen(best[None]))[0])

