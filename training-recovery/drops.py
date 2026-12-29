import subprocess,sys,concurrent.futures as cf
def go(t):
 with open(t[0]+t[1]+'-'+t[3]+'.log','w') as log:
  r=subprocess.run(['node','../app/drop-test.mjs',*t],stdout=log,stderr=log)
 r.check_returncode()
 print(t,'done',flush=True)
with cf.ThreadPoolExecutor(5) as ex:list(ex.map(go,[(sys.argv[1],sys.argv[2],sys.argv[3],s) for s in '01345']))
