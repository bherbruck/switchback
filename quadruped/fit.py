import numpy as np,mujoco as m,xml.etree.ElementTree as E
from scipy.ndimage import gaussian_filter1d as blur
from scipy.interpolate import CubicSpline
from scipy.linalg import solve_banded
from pathlib import Path as P
import time,sys,json
kinds=['FL','FR','RL','RR']
idx=np.array([i for i in range(7,23) if (i-7)%4!=3]);vi=idx-1
def model(mu=.9,step=0,load=0,dt=.001,visual=False):
 r=E.parse(P(__file__).with_name('physical.xml')).getroot()
 if not visual:
  r.remove(r.find('asset'))
  for w in r.iter('body'):
   for g in w.findall('geom[@type="mesh"]'):w.remove(g)
 for g in r.iter('geom'):
  if g.get('friction'):g.set('friction',f'{mu} .003 .0001')
  if g.get('name')=='sill':
   if not step:r.find('worldbody').remove(g)
   else:g.set('pos',f'.242 0 {step*.0005}');g.set('size',f'.012 .5 {step*.0005}')
 if load:
  b=E.SubElement(r.find('worldbody/body'),'body',name='payload',pos='0 0 .23')
  E.SubElement(b,'inertial',mass=str(load),pos='0 0 0',diaginertia=' '.join([str(load*.00065)]*3))
 r.find('option').set('timestep',str(dt))
 return m.MjModel.from_xml_string(E.tostring(r,encoding='unicode'))
def ik(body,feet,roll=1):
 x=feet[:,:,0]-body[:,None,0]-[142,142,-142,-142]
 y=feet[:,:,1]-body[:,None,1]-[54,-54,54,-54]
 h=body[:,None,2]-feet[:,:,2]
 w=np.array([67.75,-67.75]*2)
 dx=x;dy=y
 for _ in range(4):
  z=np.sqrt(dy**2+h**2-w**2)
  knee=-np.arccos(np.clip((dx*dx+z*z-86**2-96**2)/(2*86*96),-.999,.999))
  pitch=np.arctan2(-dx,z)-np.arctan2(96*np.sin(knee),86+96*np.cos(knee))
  hip=np.arctan2(dy,h)-np.arctan2(w,z)
  dx=x+roll*13*(pitch+knee+.52);dy=y-roll*13*hip
 q=np.zeros((len(body),23))
 q[:,:3]=body*.001;q[:,2]-=.182
 q[:,3]=1;q[:,idx]=np.stack([hip,pitch,knee],-1).reshape(len(q),12)
 return q
def smoothcorrection(error,dt=.01):
 n=len(error);z=.014/(dt*dt)
 ab=np.full((3,n),-z);ab[1]=1+2*z;ab[1,0]=ab[1,-1]=1+z
 return solve_banded((1,1),ab,error)
