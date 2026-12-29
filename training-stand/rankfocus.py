import numpy as np, subprocess, concurrent.futures as cf, json
from pathlib import Path
logs=[json.loads(l)for l in open('focus.jsonl')]
seeds=[1189,73645,22553,79762,56943,531,53242,7275,427,15141,91450,19427,32715,10602,1256,18359]
params={'c'+str(i):v for i,v in enumerate(json.load(open('chosen.json')))}
params.update({str(l['g'])+s[0]:l[s]for l in logs for s in ('weights','center') if s=='center' or sum(r[2]==0 for r in l['samples'])>=2})
def job(seed):
 data=''.join(json.dumps([seed,w,4,1950])+'\n'for w in params.values())
 p=subprocess.run(['node','workertrain.mjs'],input=data,text=True,stdout=-1,stderr=-1)
 if p.returncode:raise ValueError(p.stderr[-250:])
 return [json.loads(l)for l in p.stdout.splitlines()]
with cf.ThreadPoolExecutor(9)as ex:results=list(ex.map(job,seeds))
cost=np.array([[min(50,a[0])+(0 if a[1]>0 else 18)+(0 if len(a)==11 and abs(a[-1]-1098)<125 else 25)for a in row]for row in results])
ids=[0,1]
v=cost[:,:2].min(1)
for i in range(5):
 scores=np.minimum(v[:,None],cost).mean(0)+.02*cost.mean(0)
 scores[ids]=1e5
 j=np.argmin(scores)
 ids.append(j);v=np.minimum(v,cost[:,j])
 print(list(params)[j],v.mean(),(v<15).sum(),cost[:,j].round(1))
Path('focused.json').write_text(json.dumps([list(params.values())[j]for j in ids]))
Path('options.json').write_text(json.dumps(dict(seeds=seeds,keys=list(params),selected=[list(params)[j] for j in ids],data=results)))
