import subprocess,json,time
import numpy as np
trains=[427,60606,8003,99175,3842,14929,631,71256,67440,33333,92134,41936,26622,46425,65000,4109]
tests=[114,48000,90001,16156,12032,82535,56261,63133,8476,25205,17234,88542,34291,32007,6241,6899,9919,54271,65893,1111,2222,3333,4444,5555]
class Pool:
 def __init__(self,worker='workers.mjs'):
  self.p=subprocess.Popen([subprocess.check_output(['node','-p','process.execPath'],text=True).strip(),worker],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
 def run(self,tasks):
  self.p.stdin.write(json.dumps(tasks)+'\n');self.p.stdin.flush()
  return json.loads(self.p.stdout.readline())
 def stop(self):
  self.p.stdin.write('"exit"\n');self.p.stdin.close();self.p.wait(timeout=5)
if __name__=='__main__':
 p=Pool();st=time.time()
 for dv in [0,.05,-.05]:
  z=p.run([dict(seed=s,T=2200,cmd=i%2,dv=dv) for i,s in enumerate(trains)])
  print(dv,time.time()-st,[(r['seed'],r['dt'],round(r['cost'],2),round(r['dx'],2)) for r in z],flush=True)
 p.stop()
