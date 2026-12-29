from depth import *
stance=np.array(json.load(open('down.json'))['stance'])
x0=np.r_[0,0,.245,0,1,0,0,stance,np.zeros(18)]
x=simulate(x0,np.tile(stance,[1,1400,1]))[0,-1]
lo=np.array([-.556,-.522,-2.057]*2);hi=np.array([.556,1.568,-.002]*2)
def tilt(y):
 w,i,j,k=np.moveaxis(y[...,3:7],-1,0)
 return 1-2*(i*i+j*j),2*(j*k+i*w),2*(i*k-j*w)
def pack(z):return np.clip(z,lo,hi)
def play(poses,n,end=100):
 u=np.tile(poses.repeat(n,axis=1),[1,1,2])
 return simulate(x,np.concatenate([u,np.tile(stance,[len(u),end,1])],1))
if __name__=='__main__':
 tag=sys.argv[2];N=int(sys.argv[3]);sign=int(sys.argv[4]);seed=int(sys.argv[5])
 def test(g):
  poses=pack(g.reshape(-1,8,6))
  y=play(poses,N,180)
  u,r,q=tilt(y)
  a=np.arctan2(r*sign,-u)
  rate=np.max(sign*y[:,:,22],axis=1)
  # peak angle with a small bonus for converting impulse into rotation
  score=np.max(a,axis=1)+.15*np.max(1+u,axis=1)+.025*rate+.05*np.mean(a,axis=1)
  return -score,np.c_[np.max(a,axis=1),rate,np.max(1+u,axis=1)]
 start=np.tile(stance[:6],(8,1))
 start[:2]=[.5,1.56,-.01,.5,-.52,-2.04]
 start[2:5]=[-.55,-.5,-2,-.55,1.56,-.01]
 start[5:]=[.5,.8,-1,.55,1.56,-.01]
 if sign==-1:start=start[:,[3,4,5,0,1,2]]*[-1,1,1,-1,1,1]
 if seed%2:start[:]=np.tile(stance[:6],(8,1))
 train(test,start,91,.61,tag,28,seed)
