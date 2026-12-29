from base import *
g=C.CDLL(str(Path('gait.dll').resolve()))
g.walks.argtypes=[C.c_int,C.c_int,P,P,P,C.c_double,P]
assert g.start()==23
eq=np.load('eq.npy')
ic=np.r_[eq[1:24],np.zeros(22)]
ic[2]-=.00016
b=eq[-12:].copy()
scale=np.array([.05,.09,.04,6,.06,.6,.03,.02,.02,.18,.08,.003,.55,.005,.005,.006,.004,.002,.002,.0008,.035,.003,.002,.002,.04,.03,.002,.002,.06,.05,.5,.4,.05,.05,.9,.65,.13,.13,.7,.5,.45,.35,.04,.04])
a0=np.array([.135,.19,0.,12.,.19,0,0,.022,0,0,0,0,.4,0.,0.,.009,.003,0.,0.,0.,0.,0.,-.001,0.,0,0,0,0,0,0,0,0,0,0,0,0,-.05,0,0,0,0,0,0,0])
def params(x):
 a=x*scale+a0
 a[:,0]=a[:,0].clip(.09,.19);a[:,7]=a[:,7].clip(.006,.07)
 return a
def roll(x,T=2000,v=.08,start=ic):
 a=np.ascontiguousarray(params(x));n=len(a)
 s=np.ascontiguousarray(np.broadcast_to(start,(n,45)),dtype='d')
 out=np.empty((n,T//10,90))
 g.walks(n,T,a.ctypes.data,b.ctypes.data,s.ctypes.data,v,out.ctypes.data)
 return out
def show(y):
 print('ms Pitch COMx COMz  off   V    vel   yaw  roll  zL zR xL xR sat')
 for i,r in enumerate(y):
  if i%4==3:
   print('%4d'%((i+1)*10),' '.join('%5.2f'%a for a in r[[80,48,50,82,81,83,84,85]]),' '.join('%4d'%round(r[j]*1e3) for j in (59,62,57,60)),int(r[77]))
def score(x,T=1900,v=.08,start=ic):
 y=roll(x,T,v,start);N=len(x)
 p=y[:,:,80];z=y[:,:,50]
 t=np.arange(1,T//10+1)*.01
 dist=y[:,:,48]-y[:,0:1,48]
 goal=v*np.maximum(0,t-.18)
 vel=y[:,:,81]
 dx=dist-goal
 lost=(np.abs(p)>.58)|(np.abs(y[:,:,85])>.57)|(z<.15)
 cost=(np.minimum(1,(p/.23)**2)*2+np.minimum(1,(dx/.06)**2)*2.2+np.minimum(1,(z-.263)**2*500)+np.minimum(1,((vel-v)/.28)**2)+np.minimum(1,abs(y[:,:,84])**2*6)+np.minimum(1,abs(y[:,:,85])**2*15)+lost*5+y[:,:,79].clip(0,1)*2)
 cost+=.008*y[:,:,77]+.02*y[:,:,78]+np.mean(np.maximum(abs(y[:,:,idx+22])-4.7,0)**2,axis=2)*.02
 cost-=.5*np.minimum(1,np.maximum(0,np.abs(y[:,:,59]-y[:,:,62])/.006))
 total=cost.mean(1)+.005*np.mean(x**2,axis=1)
 return total,np.array([dist[:,-1],p[:,-1],y[:,-1,84],np.mean(lost,axis=1),y[:,:,77].sum(1),np.abs(y[:,:,59]-y[:,:,62]).mean(1)]).T
if __name__=='__main__':
 x=np.zeros(44) if len(sys.argv)<2 else np.load(sys.argv[1])
 name=sys.argv[2] if len(sys.argv)>2 else 'walk'
 if len(sys.argv)<4:
  best=train(score,x,180,.37,name,50)
 else:best=x
 show(roll(best[None],2800)[0])

