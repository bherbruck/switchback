from clean import *
from walk import params
def export(rise='clean',walk='stride',name='app/hind.json'):
 x=np.load(rise+'.npy')[None]
 if x.shape[1]==8:
  c=np.concatenate([initial[None,None,45:],expand(x*sc),np.broadcast_to(eq[-12:],(1,2,12))],axis=1)
  dt=120
  f=CubicSpline(np.arange(c.shape[1])*dt,c,axis=1,bc_type='clamped')
 else:
  dt=60;f=raw(x)
 a=params(np.load(walk+'.npy')[None])[0]
 data=dict(a=a.tolist(),bias=eq[-12:].tolist(),dt=dt,control=f.c[:,:,0].tolist(),speed=.115 if 'stride' in walk else .08)
 Path(name).write_text(json.dumps(data,separators=(',',':')))
if __name__=='__main__':export(*sys.argv[1:])
