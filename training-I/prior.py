from tip import *
def prior():
 return np.concatenate((pack(np.load('tipB.npy')).repeat(171,axis=0)[:1080],pack(np.load('fixedE.npy')).repeat(165,axis=0)[:740],pack(np.load('fixedG.npy')).repeat(145,axis=0)))
if __name__=='__main__':
 y=play(prior()[None],1,350)[0]
 u,r,v=tilt(y);a=np.arctan2(r,-u)
 print('peak',np.argmax(a),np.argmin(a))
 for i in range(140,307,6):
  print(i,*(round(float(v),2) for v in [a[i],y[i,22],*y[i,7:13]]))
