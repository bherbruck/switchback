from native import *
out=[]
for sign in (1,-1):
 d=np.load(f'side{int(sign<0)}.npz')
 y,q,e,plans=[d[k] for k in ['y','q','e','plans']]
 for i in range(len(x)):
  idx=np.argsort(q[i,:,0])[::-1]
  for j in idx[:5]:
   a=sign*np.arctan2(e[i,j,:,1],-e[i,j,:,2])
   if a.max()<1.13:continue
   h=int(np.argmax(a>.98))
   if h<6:continue
   T=(h+1)*50
   v,_=evaluate([i],plans[j],T,X=y[:,int(sign<0),10:])
   out.append([i,int(sign<0),v[0,0,10:].tolist()])
P('late.json').write_text(json.dumps(out))
