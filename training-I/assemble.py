from prior import *
for name,num,t in [('tipJ',145,2010)]:
 z=pack(np.load(name+'.npy')).repeat(num,axis=0)
 u=np.r_[prior()[:t],z]
 def chunks(u):
  starts=[0]+(1+np.flatnonzero(np.any(np.diff(u,axis=0),axis=1))).tolist()
  return [[e]+u[b].tolist() for b,e in zip(starts,starts[1:]+[len(u)])]
 Path(name+'.json').write_text(json.dumps(chunks(u)))
 y=play(u[None],1,650)[0]
 print(name,tilt(y)[0][::20].round(2))
