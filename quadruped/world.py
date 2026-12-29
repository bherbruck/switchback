"""Generate sloped, rippled training surfaces in SI units."""
from pathlib import Path
import numpy as np, xml.etree.ElementTree as E
def waves(x,y,key):
 return .0026*np.sin(16*x+key)*np.cos(11*y-key)+.0017*np.sin(27*y+8*x+key*.7)+.0014*np.sin(31*x-13*y-key)
def terrain(key=0,scale=1.):
 v=np.linspace(-2,2,81)
 x,y=np.meshgrid(v,v)
 return waves(x,y,key)*scale
def noise_field(seed):
 from scipy.ndimage import gaussian_filter
 rng=np.random.default_rng(seed)
 h=0
 for sigma,amp in [(5,.005),(2,.003),(1,.0017),(.55,.00065)]:
  p=gaussian_filter(rng.normal(size=(121,121)),sigma,mode="reflect")
  h=h+amp*p/p.std()
 y,x=np.mgrid[-2:2:121j,-2:2:121j]
 return .016*np.tanh(h/.016)*np.clip((np.hypot(x,y)-.20)/.18,0,1)
def obstacles(course):
 # Center xy, full dimensions xyz in metres.
 if course=='rails':return [(x,.14,.008,.22,.006) for x in (.294,.439,.583)]+[(x,-.14,.008,.22,.005) for x in (.331,.478,.626)]
 if course=='weave':return [(.365,-.115,.12,.30,.14),(1.075,.115,.12,.30,.14),(1.785,-.115,.12,.30,.14)]
 return []
def xml(grade=(0,0),key=None,scale=1.,mu=.9,mass=0,dt=.001,seed=None,course=None,pads=False):
 r=E.parse(Path(__file__).with_name('physical.xml')).getroot()
 floor=r.find('worldbody/geom[@name="ground"]')
 for g in r.iter('geom'):
  if g.get('friction'):g.set('friction',f'{mu} .003 .0001')
 if key is None and seed is None:
  x,y=grade
  floor.set('quat',f'1 {y/2} {-x/2} 0')
 else:
  h=terrain(key,scale) if seed is None else noise_field(seed)
  mn,mx=h.min(),h.max()
  E.SubElement(r.find('asset'),'hfield',name='trail',nrow=str(len(h)),ncol=str(len(h)),size=f'2 2 {mx-mn} .03',elevation=' '.join('%.6f'%z for z in np.flipud(h).flat))
  floor.set('type','hfield');floor.set('hfield','trail');floor.attrib.pop('size')
  floor.set('pos',f'0 0 {mn}')
 if pads:
  for code in ['FL','FR','RL','RR']:
   g=r.find(f".//geom[@name='{code}toe']")
   b=r.find(f".//geom[@name='{code}toe']/..")
   E.SubElement(b,'site',name=code+'pad',pos=g.get('pos','0 0 0'),size=str(float(g.get('size'))+.0002),type='sphere',rgba='0 0 0 0')
   E.SubElement(r.find('sensor'),'touch',name=code+'force',site=code+'pad')
 for i,(x,y,l,w,h) in enumerate(obstacles(course)):
  E.SubElement(r.find('worldbody'),'geom',name='obstacle'+str(i),type='box',size=f'{l/2} {w/2} {h/2}',pos=f'{x} {y} {h/2}',friction=f'{mu} .003 .0001')
 if mass:
  b=E.SubElement(r.find('worldbody/body'),'body',name='payload',pos='0 0 .23')
  E.SubElement(b,'inertial',mass=str(mass),pos='0 0 0',diaginertia=' '.join([str(mass*.00065)]*3))
 r.find('option').set('timestep',str(dt))
 if r.find("size") is None:E.SubElement(r,'size',memory="1M")
 return E.tostring(r,encoding='unicode')
def generate():
 rng=np.random.default_rng(9223)
 folder=Path('worlds');folder.mkdir(exist_ok=True)
 for j in range(48):
  pars=dict(mu=rng.uniform(.52,1.05),mass=rng.uniform(0,.115) if j%4 else 0,dt=.001)
  if j%5==0:pars.update(key=j,scale=rng.uniform(.5,1.3))
  elif j%5!=1:pars.update(grade=rng.uniform(-.036,.036,2))
  (folder/f'{j}.xml').write_text(xml(**pars))
if __name__=='__main__':generate()



