"""GPU PPO with CPU parallel MuJoCo environments. Usage: python train.py <mujoco package directory> [updates] [seed]"""
import os,sys,ctypes as C, numpy as np, time,math,json
from pathlib import Path
import torch
from torch import nn
torch.set_num_threads(2)
torch.backends.cuda.matmul.allow_tf32=True
seed=int(sys.argv[3]) if len(sys.argv)>3 else 8451
torch.manual_seed(seed)
print('training seed',seed,torch.cuda.get_device_name(),flush=True)
handle=os.add_dll_directory(str(Path(sys.argv[1]).resolve()))
pool=C.CDLL(str(Path('pool.dll').resolve()))
pointer=C.c_void_p
pool.start.argtypes=[C.c_int,pointer,pointer,pointer,C.c_int]
pool.advance.argtypes=[pointer]*5
pool.advance.restype=None
n=2048;T=24
bank=np.load('bank.npz')
q0=bank['q0'].copy();refs=np.ascontiguousarray(bank['ref'])
# The recorded S8 reference banks include four unpowered ankle angles in q0.
# Their target streams already contain only the twelve driven joints.
if q0.shape==(23,):q0=np.delete(q0,[10,14,18,22])
assert q0.shape==(19,)
assert refs.shape==(30,1248,27) and refs.dtype==q0.dtype==np.float64
obs=np.zeros((n,18),np.float32);r=np.empty(n,np.float32);done=np.empty_like(r);info=np.empty((n,4),np.float32)
code=pool.start(n,q0.ctypes.data,refs.ctypes.data,obs.ctypes.data,seed)
assert code==0,code
print('MuJoCo environments',n,flush=True)
def net(k):
 return nn.Sequential(nn.Linear(18,32),nn.Tanh(),nn.Linear(32,32),nn.Tanh(),nn.Linear(32,k)).cuda()
actor=net(3);critic=net(1)
with torch.no_grad():
 old_actor=np.load('previous.npz')
 for i,p in enumerate(actor.parameters()):
  a=old_actor['arr_'+str(i)]
  if i==0:a=np.pad(a,((0,0),(0,2)))
  if i==4:a=np.pad(a,((0,1),(0,0)))
  if i==5:a=np.pad(a,(0,1))
  p.copy_(torch.tensor(a,device='cuda'))
opt=torch.optim.Adam([dict(params=actor.parameters(),lr=.002),dict(params=critic.parameters(),lr=.005)],fused=True)
folder=Path('weights');folder.mkdir(exist_ok=True)
def save(i):
 np.savez(folder/f'p{i:03}.npz',*[p.detach().cpu().numpy() for p in actor.parameters()])
save(0)
updates=int(sys.argv[2]) if len(sys.argv)>2 else 100
start=time.perf_counter()
buf=np.empty((T,n,26),np.float32)
metrics=np.empty((T,n,4),np.float32)
def cuda(x):return torch.as_tensor(x,device='cuda')
with open('train.csv','w') as log:
 print('update,steps,seconds,reward,tilt_rms_deg,gyro_rms,tracking_error,falls,std,kl',file=log,flush=True)
 for it in range(1,updates+1):
  sigma=.105-.081*min(1,it/(updates*.9))
  opt.param_groups[0]['lr']=.0012*(sigma/.105)
  with torch.no_grad():
   noise=torch.randn(T,n,3,device='cuda')*sigma
   for t in range(T):
    mu=actor(cuda(obs))
    aa=torch.cat((mu,mu+noise[t]),dim=1).cpu().numpy()
    buf[t,:,:18]=obs;buf[t,:,18:24]=aa
    ac=aa[:,3:].copy()
    pool.advance(ac.ctypes.data,obs.ctypes.data,r.ctypes.data,done.ctypes.data,info.ctypes.data)
    buf[t,:,24]=r;buf[t,:,25]=1-done;metrics[t]=info
   b=cuda(buf)
   x=b[:,:,:18].reshape(-1,18);mean=b[:,:,18:21].reshape(-1,3);a=b[:,:,21:24].reshape(-1,3)
   value=critic(x).reshape(T,n);v=critic(cuda(obs)).view(-1)
   adv=torch.zeros_like(value);u=0.
   for t in reversed(range(T)):
    u=b[t,:,24]+.962*b[t,:,25]*(v+.94*u)-value[t]
    adv[t]=u;v=value[t]
   ret=(value+adv).flatten()
   adv=(adv.flatten()-adv.mean())/(adv.std()+1e-6)
   old=-.5*((a-mean)/sigma).square().sum(-1)
  for epoch in range(4):
   for ix in torch.randperm(T*n,device='cuda').split(4096):
    inp=x[ix];new=actor(inp)
    ratio=torch.exp(-.5*((a[ix]-new)/sigma).square().sum(-1)-old[ix])
    policy=-torch.minimum(adv[ix]*ratio,adv[ix]*ratio.clamp(.82,1.18)).mean()
    val=(critic(inp).flatten()-ret[ix]).square().mean()
    opt.zero_grad(set_to_none=True)
    (policy+.1*val).backward()
    nn.utils.clip_grad_norm_(actor.parameters(),.6)
    nn.utils.clip_grad_norm_(critic.parameters(),3)
    opt.step()
  with torch.no_grad():kl=float(.5*((actor(x)-mean)/sigma).square().sum(-1).mean())
  elapsed=time.perf_counter()-start
  mt=metrics.mean((0,1))
  line=f'{it},{it*n*T},{elapsed:.2f},{buf[:,:,24].mean():.5f},{math.degrees(math.sqrt(mt[0])):.4f},{math.sqrt(mt[1]):.5f},{math.sqrt(mt[2]):.5f},{int(metrics[:,:,3].sum())},{sigma:.4f},{kl:.6f}'
  print(line,file=log,flush=True);print(line,flush=True)
  if it%5==0 or it==1 or it==updates:save(it)
  if it%20==0 or it==updates:torch.save(dict(actor=actor.state_dict(),critic=critic.state_dict(),opt=opt.state_dict(),update=it,seed=seed),'training.pt')

