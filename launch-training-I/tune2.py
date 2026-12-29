import sys, shutil
tag=sys.argv[1]
from base import *
init=np.array(json.load(open(tag+'.json')))
ref=np.array(json.load(open('ref.json')))
ref=np.delete(ref,[10,14,18,22,32,36,40,44],axis=1)
config=json.load(open("baserise.json"))
dt=config['dt']
orig=np.array(config['control'])
def gen(p):
 z=np.zeros((len(p),21,12))
 z[:,3:17:2,:]=expand(p.reshape(-1,7,6)*[.03,.085,.09,.03,.085,.09])
 z[:,4:16:2,:]=(z[:,3:15:2,:]+z[:,5:17:2,:])*.5
 z[:,2,:]=z[:,3,:]*.5;z[:,16,:]=z[:,15,:]*.5
 return CubicSpline(np.arange(21)*60,z,axis=1,bc_type='clamped').c.swapaxes(1,2) + orig[:,None,:,:]
def test(p):
 co=gen(p)
 t=np.arange(1,61)[None,None,:,None]
 a,b,c,d=[f[:,:,None,:] for f in co]
 u=(((a*t+b)*t+c)*t+d).reshape(len(p),1200,12)
 y=simulate(init,u.clip(np.tile([-.52,-.48,-2.02],4),np.tile([.52,1.54,-.025],4)))
 err=y[:,:,:37]-ref
 pitch=theta(y)-theta(ref)
 def loss(e,t):
  return 60*(pitch[:,t])**2+1.3*np.sum(e[:,22:25]**2,1)+2*np.sum(e[:,19:22]**2,1)+.6*np.sum(e[:,idx]**2,1)+.002*np.sum(e[:,idx+18]**2,1)+6*(e[:,4]**2+e[:,6]**2)
 val=loss(err[:,-1],-1)+.13*loss(err[:,-6],-6)+.07*loss(err[:,-12],-12)+.004*np.sum(pitch**2,1)+.001*np.sum(p**2,1)
 val+=y[:,-1,0]*2
 return val, np.c_[theta(y)[:,-1],pitch[:,-1],err[:,-1,23],err[:,-1,19]]
seed=np.zeros(42)
print(test(seed[None]))
best=train(test,seed,105,.22,tag,28,seed=421)
config['control']=gen(best[None])[:,0].tolist()
Path(tag+'-hind.json').write_text(json.dumps(config))
