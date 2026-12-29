from train import *
dll=C.CDLL(str(Path('launch.dll').resolve()))
dll.start.argtypes=[I,C.c_char_p];dll.launch.argtypes=[I,I]+[P]*8+[I];dll.launch.restype=None
for i,f in enumerate(files):assert dll.start(i,str(f).encode())==19
def ease(v):
 v=np.clip(v,0,1);return v*v*(3-2*v)
def generate(pulses,ctrl=cfg):
 count=np.arange(240.,1200.)
 t=count[None]+np.array(pulses)[:,None]*ease((count-530)/180)*ease((1040-count)/175)
 j=(t/60).astype(int);x=t[:,:,None]%60+1
 A,B,C1,D=np.array(ctrl['control'])
 return ((A[j]*x+B[j])*x+C1[j])*x+D[j]
def evaluate(tr,tags,T=850):
 n=len(tags);env=np.repeat(np.array([lookup[q['tag']] for q in tags],np.int32),len(tr))
 W=np.array(load('chosen'));st=np.repeat(np.array([q['x'] for q in tags]),len(tr),axis=0)
 u=np.ascontiguousarray(tr.clip(np.tile([-.52,-.48,-2.02],4),np.tile([.52,1.54,-.025],4)))
 out=np.empty((len(env),8))
 dll.launch(len(env),T,*[q.ctypes.data for q in [a,b,st,k,W,env,out,u]],len(tr))
 return out.reshape(n,len(tr),8)
def loss(y,T):
 t,x,d,p,r,c,ang,init=y.transpose(2,0,1)
 return 8*(1-t/T)+3*(t<T)+np.minimum(7,c)*.5+np.minimum(5,np.abs(init)/.05)+np.minimum(5,np.abs(ang)/.2)*.45
if __name__=='__main__':
 pulses=np.arange(-54,55,3);tags=data[:-1];T=1100
 y=evaluate(generate(pulses),tags,T);l=loss(y,T)
 for j,d in enumerate(tags):
  print(d['tag'],round(y[j,len(pulses)//2,-1],3),pulses[np.argmin(l[j])],pulses[y[j,:,0]>=T].tolist(),l[j].min().round(2))
