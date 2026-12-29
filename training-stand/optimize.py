from pool import *
import cma
from pathlib import Path as P
rng=np.random.default_rng(8123)
sc=np.array([.003,.003,.19,.19,.0014,.0014,.018,.001,.038,.003,.024,.16,.0017,.0017,.0017,.024,.001,.013,.07,.0012,.0012,.0012])
es=cma.CMAEvolutionStrategy(np.zeros(len(sc)),.47,{'seed':9101,'popsize':10,'maxstd':1.6,'verbose':-9})
p=Pool()
def batch(gen):
 n=6
 return [dict(seed=int(seed),cmd=int(cmd),dv=float(dv),tilt=float(tilt),T=1350 if gen<15 else 1750)
 for seed,cmd,dv,tilt in zip(rng.choice(trains,n,replace=False),[0,0,1,1,int(rng.choice([2,4,0])),int(rng.choice([2,3,5]))],[.04,.08,.075,-.075,-.035,0],rng.uniform(-.22,.22,n))]
def run(params,b):
 r=p.run([{**case,'coef':(sc*z).tolist()} for z in params for case in b])
 costs=np.array([a['cost'] for a in r]).reshape(len(params),len(b))
 cost=costs.mean(1)+.06*costs.max(1)+.015*np.mean(np.square(params),axis=1)
 return cost
st=time.time()
for i in range(38):
 x=es.ask();b=batch(i)
 cost=run(x,b)
 es.tell(x,cost)
 data=dict(it=i,sigma=es.sigma,best=(x[np.argmin(cost)]*sc).tolist(),w=(es.mean*sc).tolist())
 with open('train.jsonl','a') as f:f.write(json.dumps(data)+'\n')
 print(i,round(time.time()-st,2),round(cost.mean(),4),round(cost.min(),4),round(es.sigma,3),flush=True)
p.stop()
