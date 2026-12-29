import numpy as np,mujoco as m
from scipy.optimize import root
M=m.MjModel.from_xml_path('robot.xml');d=m.MjData(M);idx=np.array([7,8,9,11,12,13,15,16,17,19,20,21]);vi=idx-1
toes=[M.geom(a+'toe').id for a in ('FL','FR','RL','RR')]
def pose(theta,H,K,r=0,F=.8,L=-1.4):
 d.qpos[:]=[0,0,0,np.cos(theta/2),0,-np.sin(theta/2),0,0,F,L,0,0,F,L,0,r,H,K,.0,-r,H,K,.0]
 m.mj_forward(M,d)
 d.qpos[2]=.013-d.geom_xpos[toes[2:],2].mean()
 m.mj_forward(M,d)
 return d.subtree_com[1]-d.geom_xpos[toes[2:]].mean(0)
def equilibrium(H,K,r=0,F=.8,L=-1.4):
 theta=root(lambda u:pose(u[0],H,K,r,F,L)[0],[1]).x[0]
 J=np.zeros((3,M.nv));tau=d.qfrc_bias.copy()
 for i in toes[2:]:
  p=d.geom_xpos[i].copy();p[2]=0;m.mj_jac(M,d,J,None,p,M.geom_bodyid[i]);tau-=J[2]*d.qfrc_bias[2]/2
 return theta,tau[vi]
if __name__=='__main__':
 for h in [.55,.9,1.1,1.25,1.45]:
  for k in [-1.3,-.8,-.45]:
   t,tau=equilibrium(h,k)
   print(h,k,'theta',round(np.degrees(t),2),'com',np.round(d.subtree_com[1],3),'RH',np.round(d.xpos[11],3),'tau',np.round(tau[6:9],2),'min_z',round(min(d.geom_xpos[1:,2]),3),d.ncon)
 print('mass',sum(M.body_mass),toes,M.geom('hull').id)

