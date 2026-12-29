from sensing import data,np
import torch
from torch import nn
import csv
torch.manual_seed(2303)
torch.set_num_threads(2)
torch.backends.cuda.matmul.allow_tf32=True
def dataset(seeds,passes):
 X,y=zip(*(data(i,j) for j in range(passes) for i in seeds))
 return [torch.as_tensor(np.concatenate(v),device="cuda") for v in (X,y)]
x,y=dataset(range(11000,11096),3)
a,b=dataset(range(11096,11112),1)
net=nn.Sequential(nn.Linear(75,48),nn.Tanh(),nn.Linear(48,24),nn.Tanh(),nn.Linear(24,2)).cuda()
opt=torch.optim.AdamW(net.parameters(),lr=.003,fused=True)
print(torch.cuda.get_device_name(),x.shape,a.shape,flush=True)
with open('estimator.csv','w',newline='') as f:
 log=csv.writer(f);log.writerow(['epoch','dev_precision','dev_recall','dev_accuracy','dev_clipped_load_mae_N'])
 for epoch in range(26):
  opt.param_groups[0]['lr']=.003*(.52+.48*np.cos(epoch*np.pi/25))
  for j in torch.randperm(len(y),device='cuda').split(4096):
   o=net(x[j]);truth=y[j].clip(0,9)
   loss=nn.functional.binary_cross_entropy_with_logits(o[:,0],(truth>=.8).float())+5*(o[:,1]-truth/4).square().mean()
   opt.zero_grad(set_to_none=True);loss.backward();opt.step()
  with torch.no_grad():
   o=net(a);pred=o[:,0]>0;label=b>=.8
   tp=(pred&label).sum()
   row=[epoch+1,*[round(float(z),5) for z in (tp/pred.sum(),tp/label.sum(),(pred==label).float().mean(),(o[:,1].clip(0,2.25)*4-b.clip(0,9)).abs().mean())]]
   log.writerow(row);f.flush()
   print(row,flush=True)
np.savez('footnet.npz',*[p.detach().cpu().numpy() for p in net.parameters()])
