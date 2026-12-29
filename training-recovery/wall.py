from native import *
def com(q):
 w,a,b,c=q[:,3:7].T
 return q[:,:2]+.19*np.array([2*(a*c+w*b),2*(b*c-w*a)]).T
def dist(z):
 return np.linalg.norm(np.maximum(np.abs(z-[.365,-.115])-[.06,.15],0.),axis=1)
ids=np.arange(72,90)
