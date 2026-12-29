import numpy as np,json
from scipy.interpolate import CubicSpline
from pathlib import Path
xx=np.load('launch.npy').reshape(6,6)*[.027,.052,.057,.027,.052,.057]
yy=np.stack([xx[:,i]*sign for i,sign in [(0,1),(1,1),(2,1),(0,-1),(1,1),(2,1),(3,1),(4,1),(5,1),(3,-1),(4,1),(5,1)]],axis=-1)
cc=CubicSpline([240,360,480,600,720,840,960,1200],np.pad(yy,((1,1),(0,0))),axis=0,bc_type='clamped').c
Path('rough.json').write_text(json.dumps(dict(w=json.load(open('gait.json')),lift=cc.tolist(),rail=json.load(open('rail-gait.json'))),separators=(',',':')))
