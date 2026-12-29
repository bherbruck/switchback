import torch as t, numpy as np, json,subprocess,sys,concurrent.futures as cf,time,random
from pathlib import Path
t.manual_seed(483);np.random.seed(822);random.seed(882)
device='cuda'
n=int(sys.argv[1]) if len(sys.argv)>1 else 6
workers=[subprocess.Popen(['node','workertrain.mjs'],stdin=-1,stdout=-1,stderr=open('stderr%d.log'%i,'w'),text=True)for i in range(n)]
ex=cf.ThreadPoolExecutor(n)
def simulate(p,jobs):
 rows=[]
 for j,job in jobs:
  p.stdin.write(json.dumps(job)+'\n');p.stdin.flush()
  rows.append((j,json.loads(p.stdout.readline())))
 return rows
def evaluate(ws,seeds,sub,end):
 jobs=[(i*len(seeds)+j,[int(s),w.tolist(),sub,end]) for i,w in enumerate(ws)for j,s in enumerate(seeds)]
 batch=[ex.submit(simulate,p,jobs[i::n])for i,p in enumerate(workers)]
 out=[None]*len(jobs)
 for b in batch:
  for j,row in b.result():out[j]=row
 y=np.array([r[0]for r in out]).reshape(len(ws),-1)
 return y.mean(1)+.28*y.max(1),out
X=[];Y=[]
scale=np.array([1,1,1,.6,.65,.62]*4+[1]*6)
def propose(center,dev,k):
 x=t.tensor(np.array(X[-600:])/scale,device=device,dtype=t.float)
 y=t.tensor(np.array(Y[-600:]),device=device,dtype=t.float)
 y=(y-y.mean())/(y.std()+1e-4)
 m=8
 params=[]
 for a,b in [(30,64),(64,48),(48,1)]:
  params+=[(t.randn(m,a,b,device=device)/a**.5).requires_grad_(),t.zeros(m,1,b,device=device,requires_grad=True)]
 def pred(x):
  for i in [0,2,4]:
   x=t.baddbmm(params[i+1],x,params[i])
   if i<4:x=t.nn.functional.silu(x)
  return x[:,:,0]
 opt=t.optim.AdamW(params,lr=.014,foreach=True)
 idx=t.randint(0,len(x),(m,len(x)),device=device)
 xx=x[idx];yy=y[idx]
 for i in range(65):
  opt.zero_grad(set_to_none=True)
  loss=(pred(xx)-yy).square().mean()
  loss.backward();opt.step()
 with t.no_grad():
  c=t.tensor(center/scale,device=device,dtype=t.float)
  tests=c+t.randn(8192,30,device=device)*dev
  scores=pred(tests.expand(m,-1,-1))
  order=(scores.mean(0)-.32*scores.std(0)).argsort()
  return tests[order[:k]].cpu().numpy()*scale
def run():
 print('Device',t.cuda.get_device_name(0),flush=True)
 start=time.time()
 best=np.array(json.loads(Path('stage1.jsonl').read_text().splitlines()[31])['weights']+[-.8,-.35,.4,.1,.5,.7])
 center=best.copy()
 for g in range(29):
  dev=.36*.952**g+.04
  ws=[best,center]
  for _ in range(5):
   noise=np.random.randn(30)*scale*dev
   ws.extend([center+noise,center-noise])
  if g>=4:ws.extend(propose(center,dev,6))
  else:ws.extend([best+np.random.randn(30)*scale*dev for _ in range(6)])
  ws=np.clip(ws,-3.5,3.5)
  seeds=[427,15141,73645,19427,32715,91450,2001,60606,8003,631,65000,33333]
  a=random.sample(seeds,3)+[random.randrange(10000,999999)for i in range(2)]
  scores,rows=evaluate(ws,a,3 if g<15 else 4,1550 if g<15 else 1800)
  order=scores.argsort()
  X.extend(ws);Y.extend((scores-scores.mean())/max(.1,scores.std()))
  best=ws[order[0]]
  center=.22*center+.78*ws[order[:5]].mean(0)
  data=dict(g=g,seeds=a,weights=best.tolist(),center=center.tolist(),scores=scores.tolist(),samples=rows[order[0]*5:order[0]*5+5])
  with open('clear.jsonl','a')as f:f.write(json.dumps(data)+'\n')
  Path('current.json').write_text(json.dumps(best.tolist()))
  print(g,round(time.time()-start,1),round(scores.min(),2),round(scores.mean(),2),order[0],t.cuda.memory_allocated(),data['samples'],flush=True)
try:run()
finally:
 for p in workers:p.terminate()
