from base import *
w=np.array(json.load(open('walking.json')))
assert w.shape==(STATE+12,)
def raw(x):
 a=np.concatenate([np.broadcast_to(w[STATE:],(len(x),1,12)),expand(x*np.array([.25,1.,1.,.25,1.,1.])),np.broadcast_to(initial[STATE:],(len(x),2,12))],axis=1)
 return CubicSpline(np.arange(a.shape[1])*100,a,axis=1,bc_type='clamped')
def commands(x):
 return raw(x)(np.arange(900)+1).clip(np.tile([-.52,-.48,-2.02],4),np.tile([.52,1.54,-.025],4))
seed=np.array([[0,.95,-1.38,0,1.10,-1.13],[0,.85,-1.25,0,1.0,-1.37],[0,.85,-1.1,0,1.,-1.58],[0,.83,-1.15,0,.85,-1.5],[0,.65,-1.15,0,.72,-1.36],[0,.65,-1.23,0,.72,-1.22],[0,.70,-1.20,0,.71,-1.21]])
def judge(x):
 u=commands(x);y=simulate(w[:STATE],u,5);z=y[:,:,47]
 th=theta(y);v=y[:,:,idx+NQ-1];rate=y[:,:,NQ+4]
 foot=y[:,:,53];hit=(foot[:,1:]<.0132)&(foot[:,:-1]>=.0132)
 impact=(np.diff(foot,axis=1)*200*hit).min(1)
 roll=y[:,:,4]*2
 err=y[:,-1,idx]-initial[idx]
 bad=y[:,:,79].sum(1)
 cost=5*(th[:,-1]**2+roll[:,-1]**2)+np.mean((th-np.interp(np.arange(180),[0,35,96,142,179],[1.1,.95,.38,0,0]))**2,axis=1)*2
 cost+=np.mean(roll**2,1)*4+.8*(err**2).sum(1)+np.mean((z[:,-50:]-.161)**2,1)*70+.005*np.sum(np.diff(x,n=2,axis=1)**2,(1,2))
 cost+=.0003*y[:,:,77].sum(1)+.05*np.minimum(bad,100)+np.mean(v**2,(1,2))*.024+np.mean(rate**2,1)*.018+.035*np.maximum(0,np.abs(v).max((1,2))-4.85)**2
 cost+=.18*impact**2+2*np.mean(np.abs(th[:,-36:]),1)+np.maximum(0,.004-y[:,:,76].min(1))*45+.006*np.max(np.sum(y[:,:,NQ:NQ+3]**2,2),1)
 cost+=.4*np.mean(v[:,-10:]**2,(1,2))+.00013*y[:,:,78].sum(1)+.003*np.sum(np.diff(x,axis=1)**2,(1,2))
 return cost,np.array([th[:,-1],th[:,90],roll[:,-1],bad,impact,np.abs(v).max((1,2)),y[:,:,77].sum(1)]).T
if __name__=='__main__':
 print(judge(seed[None]))
 x=train(judge,seed,220,.125,'down',42,509)
 f=raw(x[None]);Path('../app/down.json').write_text(json.dumps(dict(coeff=f.c[:,:,0].tolist(),stance=initial[STATE:].tolist(),start=w[STATE:].tolist())))
 fmt(simulate(w[:STATE],commands(x[None]))[0])

