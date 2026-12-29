from base import *
g=C.CDLL(str(Path('dynamic.dll').resolve()))
g.dynamic.argtypes=[C.c_int,C.c_int,P,P,P,P,P,P]
g.dynamic.restype=None
if g.start()!=NQ:raise RuntimeError('Rebuild dynamic.dll for the fixed-foot robot.xml')
data=json.load(open('hind.json'))
a=np.array(data['a']);b=np.array(data['bias']);w=np.array(json.load(open('walking.json')))
assert w.shape==(STATE+12,)
scale=np.array([.007,.006,.003,.003,.004,.004,.004,.002,.002,.002]+[.003,.005,.004,.002,.002,.002,.025,.025,.015,.045]*2+[.019,.019])
zero=np.zeros(32);zero[11]=.0035;zero[26]=-.032
tests=np.array([[-.045,0,0],[-.127,0,0],[-.045,1,0],[-.045,-1,0],[-.045,0,1],[-.045,0,-1],[.095,1,0],[.095,-1,0],[.097,0,1],[.097,0,-1],[-.108,.58,.28],[-.108,-.58,-.28],[.05,.68,-.68],[.05,-.68,.68]])
def run(x,tests,t=1950):
 n=len(x);m=len(tests);k=np.repeat(x*scale+zero,m,axis=0);c=np.tile(tests,(n,1)).astype('d')
 out=np.empty((n,m,10))
 g.dynamic(n*m,t,*[z.ctypes.data for z in (a,b,w,k,c,out)])
 return out
def evalp(x):
 y=run(x,tests)
 loss=y[:,:,0].mean(1)+.17*y[:,:,0].max(1)+.002*np.sum(x*x,1)
 return loss,y[:,:,0]
if __name__=='__main__':
 x=np.zeros(32) if len(sys.argv)<2 else np.load(sys.argv[1]+'.npy')
 print(run(x[None],tests)[0].round(3),flush=True)
 best=train(evalp,x,92,.21,'live',16,123)
 print(run(best[None],tests,4100)[0].round(3))

