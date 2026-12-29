import numpy as np, subprocess, concurrent.futures as cf, json
from pathlib import Path
logs=[json.loads(l) for l in open('clear.jsonl')][:21]
seeds=[427,15141,19427,32715,73645,91450,10602,53242,1256,18359,53222,531,578,7275,882,57736]
params={str(l['g'])+s[0]:l[s]for l in logs for s in ('weights','center')if l['g']>=4 and (s=='center' or sum(r[2]==0 for r in l['samples'])>=3)}
def job(seed):
 data=''.join(json.dumps([seed,w,4,1950])+'\n'for w in params.values())
 p=subprocess.run(['node','workertrain.mjs'],input=data,text=True,stdout=-1,stderr=-1)
 if p.returncode:raise ValueError(p.stderr[-250:])
 return [json.loads(l)for l in p.stdout.splitlines()]
with cf.ThreadPoolExecutor(9)as ex:results=list(ex.map(job,seeds))
cost=np.array([[min(50,a[0])+(0 if a[1]>0 else 18)+(0 if len(a)==11 and abs(a[-1]-1098)<125 else 25)for a in row]for row in results])
ids=[]
v=np.full(len(seeds),100.)
for i in range(6):
 scores=np.minimum(v[:,None],cost).mean(0)+.02*cost.mean(0)
 scores[ids]=1e5
 j=np.argmin(scores)
 ids.append(j);v=np.minimum(v,cost[:,j])
 print(list(params)[j],v.mean(),(v<15).sum(),cost[:,j].round(1))
Path('chosen.json').write_text(json.dumps([list(params.values())[j]for j in ids]))
Path('choices.json').write_text(json.dumps(dict(seeds=seeds,keys=list(params),selected=[list(params)[j] for j in ids],data=results)))
