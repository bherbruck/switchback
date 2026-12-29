from native import *
scale=np.array([.27,.42,.5,.27,.42,.5])
def clip(x):return np.clip(x,np.tile([-.556,-.522,-2.057],2),np.tile([.556,1.568,-.002],2))
def alter(base,v,start,count,td=25):
 a=np.tile(base,(len(v),1,1));u=v.reshape(len(v),count,7)
 a[:,start:start+count,1:]=clip(a[:,start:start+count,1:]+u[:,:,1:]*scale)
 dt=np.diff(a[:,:,0],axis=1,prepend=0.)
 dt[:,start:start+count]+=u[:,:,0]*td
 a[:,:,0]=np.clip(dt.round(),38,245).cumsum(1)
 return a
def quality(y):
 peak,avg,tail,depth,side,tip,rate,_,_,final=np.moveaxis(y[:,:,:10],-1,0)
 return 1.6*peak+.55*avg+1.4*tail+.65*final+.06*np.minimum(1.6,tip)-.012*np.maximum(depth-4.,0)**2
