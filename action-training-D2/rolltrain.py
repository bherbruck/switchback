from base import *
init=np.array(json.load(open('inverted.json')))
r0=np.array(json.load(open('baseroll.json')))
stand=np.array(json.load(open('down.json'))['stance'])
def gen(p):
 return np.clip(r0+p.reshape(-1,6,6),[-.553,-.52,-2.055]*2,[.553,1.568,-.005]*2)
def test(p):
 pair=gen(p)
 u=np.zeros((2*len(p),1460,12))
 u[:,990:]=stand
 b=pair.repeat(165,axis=1)
 u[:len(p),:990]=np.tile(b,[1,1,2])
 u[len(p):,:990]=np.tile(b[:,:,[3,4,5,0,1,2]], [1,1,2])*np.tile([-1,1,1],4)
 y=simulate(init.repeat(len(p),axis=0),u)
 up=1-2*np.sum(y[:,:,4:6]**2,2)
 cost=3*(1-up[:,-1])+np.mean(1-up[:,110:],1)+.3*np.mean(1-up[:,68:90],1)+.05*np.mean(1-up[:,38:55],1)+.002*np.mean(np.sum(y[:,110:,22:25]**2,2),1)
 val=cost.reshape(2,-1).sum(0)+.002*np.sum(p**2,1)
 return val, np.c_[up[:,-1].reshape(2,-1).T,up[:,95].reshape(2,-1).T]
seed=np.zeros(36)
print(test(seed[None]))
best=train(test,seed,26,.11,'roll',14,seed=224)
Path('roll.json').write_text(json.dumps(gen(best[None])[0].tolist(),indent=2))
