"""Build the standalone assets from the trained checkpoints."""
from pathlib import Path
import numpy as np,json,sys
src=Path(__file__).resolve().parents[1]/'quadruped'
sys.path.insert(0,str(src))
from sensing import Bus
out={}
for name in ('fluid','swing','policy','footnet'):
 with np.load(src/(name+'.npz'),allow_pickle=False) as data:
  # 9 significant digits preserve all Float32 values exactly.
  out[name]=[[float(f'{x:.9g}') for x in data[f'arr_{i}'].ravel()] for i in range(6)]
bus=Bus(5847)
s=bus.r.bit_generator.state['state']
out['sensor']={**{k:getattr(bus,k).tolist() for k in ('encoder','scale','bias')},'sigma':bus.sigma,'lag':bus.lag,'state':str(s['state']),'increment':str(s['inc'])}
Path(__file__).with_name('nets.json').write_text(json.dumps(out,separators=(',',':')),encoding='ascii')
