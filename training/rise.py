from base import *
t=960
goal=np.array([.0,.85,-1.44,-.025,1.12,-1.02])
seed=np.array([[0,.65,-1.45,0,.5,-1.48],[0,.30,-1.66,0,.23,-1.65],[0,.25,-1.12,0,.27,-1.9],[0,.20,-.48,0,.44,-1.84],[0,.48,-.43,0,.63,-1.59],[0,.76,-.95,0,.94,-1.34],goal,goal])
def cmds(x):
 a=x*np.array([.45,1.,1.,.4,1.,1.])
 u=np.concatenate([initial[None,None,45:].repeat(len(a),axis=0),expand(a)],axis=1)
 return CubicSpline(np.arange(9)*120,u,axis=1,bc_type='clamped')(np.arange(t)+1).clip(np.tile([-.52,-.48,-2.02],4),np.tile([.52,1.54,-.025],4))
def test(x):
 u=cmds(x);y=simulate(initial[:45],u)
 th=theta(y);r=y[:,-1];a=th[:,-1];h=y[:,:,47];z=y[:,:,50]
 pitch=-y[:,:,27]
 offset=y[:,:,48]-(y[:,:,57]+y[:,:,60])*.5
 q=y[:,:,idx]
 # give partial credit for transferring weight to the hind pair and pitching up
 cost=30*(a-1.05)**2+12*(th[:,-14]-.94)**2+8*(th[:,50]-.42)**2+3*(z[:,-1]-.26)**2*100+200*offset[:,-1]**2
 cost+=.35*pitch[:,-1]**2+.2*pitch[:,-10]**2+10*(r[:,4]**2+r[:,6]**2)+.01*np.sum(r[:,26:29]**2,1)
 cost+=1200*((r[:,59]-.013)**2+(r[:,62]-.013)**2)+.8*np.sum((r[:,idx]-expand(goal))**2,1)
 cost+=.001*y[:,:,79].sum(1)+.00003*y[:,:,77].sum(1)+.00015*y[:,:,78].sum(1)+.008*np.sum(np.diff(x,axis=1)**2,(1,2))
 cost+=np.mean(np.maximum(0,abs(np.diff(u,axis=1))*1000-4.6)**2,(1,2))*.012
 return cost,np.array([a,pitch[:,-1],r[:,50],offset[:,-1],th.max(1),r[:,59],y[:,:,79].sum(1)]).T
if __name__=='__main__':
 x=seed if len(sys.argv)<2 else np.load(sys.argv[1])
 name=sys.argv[2] if len(sys.argv)>2 else 'rise'
 print(test(x[None]))
 if len(sys.argv)<4:x=train(test,x,150,.21,name,48)
 fmt(simulate(initial[:45],cmds(x[None]))[0])
