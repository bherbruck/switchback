from pool import *
from pathlib import Path as P
import sys
def stat(r):
 return len(r),sum(v['ok'] for v in r),sum(bool(v['landed']) for v in r),round(np.mean([v['cost'] for v in r]),3),round(np.median([v['prms'] for v in r])*57.3,3),round(np.median([v['rrms'] for v in r])*57.3,3),round(np.median([v['power'] for v in r]),3)
history=[json.loads(l) for l in P('train.jsonl').read_text().splitlines()]
p=Pool();st=time.time()
if __name__=='__main__':
 if 'score' in sys.argv:
  candidates=[('stock',None)]
  for j in sorted(set([7,13,19,25,len(history)-1])):
   if j>=len(history):continue
   candidates.append((f'mean{j}',history[j]['w']))
  candidates.append(('averaged',np.mean([v['w'] for v in history[8:]],axis=0).tolist()))
  cases=[dict(seed=s,cmd=i%6,dv=[.016,.07,-.055,.095][i//4],T=2400,brake=True) for i,s in enumerate(trains)]
  pool=[]
  for name,w in candidates:
   r=p.run([{**z,'coef':w} for z in cases])
   val=stat(r)
   print(name,val,round(time.time()-st,2),flush=True)
   pool.append(dict(name=name,w=w,r=r,val=val))
  winner=min(pool[1:],key=lambda v:v['val'][3])
  print('winner',winner['name'],flush=True)
  P('selection.json').write_text(json.dumps(pool))
  P('balance.json').write_text(json.dumps(winner['w']))
 if 'test' in sys.argv:
  w=json.loads(P('balance.json').read_text())
  experiments=[('steady',lambda i:dict(cmd=i%2,T=3600)),('mix',lambda i:dict(cmd=i%6,T=3200,brake=True)),('surge',lambda i:dict(cmd=i%2,T=3000,dv=.065)),('mixed kinematics',lambda i:dict(cmd=i%6,T=3000,dv=[-.055,.085,0,.035][i//6],tilt=[-.17,.23,-.28,.1][i%4]))]
  allruns={}
  for name,fn in experiments:
   allruns[name]={}
   for opt in ['stock','trained']:
    r=p.run([dict(seed=s,**fn(i),land=True,coef=w if opt=='trained' else None) for i,s in enumerate(tests)])
    print(name,opt,stat(r),round(time.time()-st,2),flush=True)
    allruns[name][opt]=r
   P('heldout.json').write_text(json.dumps(allruns))
 p.stop()
