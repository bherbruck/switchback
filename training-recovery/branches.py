from native import *
ids=np.arange(len(x))
def assess():
 for shift in [0,1]:
  ps=[belly,mirror(belly)]
  y,z=evaluate(ids,ps,1000,10)
  X=np.vstack([y[:,shift,10:]])
  choices=[]
  for a in range(-120,121,30):
   for b in range(-50,61,25):
    plan=ps[shift][6:].copy()
    plan[:,0]-=1000;plan[1:,0]+=a;plan[2:,0]+=b
    choices.append(plan)
  q,e=evaluate(ids,choices,900,50,X=X)
  np.savez(f'side{shift}',y=y,q=q,e=e,plans=np.array(choices))
  print(shift,flush=True)
if __name__=='__main__':assess()
