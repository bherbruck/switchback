// Batched physics for residual PPO. One independent MuJoCo state per trajectory.
#include <mujoco/mujoco.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
#include <omp.h>
using namespace std;
#define API extern "C" __declspec(dllexport)
struct Env {
 mjData* d=nullptr;
 mjModel* m=nullptr;
 mt19937 rng;
 int row=0,t=0,horizon=0,delay=0,push=0;
 double leg=0,rate=0,past[6]={},filtered[6]={}; double a[2],bias[2],gap,kp,fx,fy;
 double u(){return (double)rng()/4294967296.;}
};
vector<Env> env;
mjModel* model[48];
double *initq,*bank;
int N;
const double PI=3.141592653589793;
const int J[12]={7,8,9,10,11,12,13,14,15,16,17,18};
inline double sq(double v){return v*v;}
inline double clip(double v,double b){return max(-b,min(b,v));}
void reset(Env& e){
 int id=e.rng()%48;if(e.u()<.69)id=1+5*(e.rng()%10);
 e.m=model[id];
 auto m=e.m;
 if(!e.d)e.d=mj_makeData(m);
 auto d=e.d;
 mj_resetData(m,d);
 copy(initq,initq+19,d->qpos);
 d->qpos[2]+=(id%5==1?0.:.007);
 e.t=0;e.row=e.rng()%30;if(e.u()<.40)e.row=e.rng()%6;e.horizon=175+e.rng()%438;
 e.a[0]=e.a[1]=0;e.leg=0;e.rate=0;for(int k=0;k<6;k++)e.past[k]=e.filtered[k]=0;
 for(auto &x:e.bias)x=.003*(e.u()-.5);
 e.kp=27+e.u()*6;
 e.gap=.00436*e.u();e.delay=e.rng()%7;
 if(e.u()<.68){e.kp=30;e.delay=0;e.gap=0;}
 e.push=40+e.rng()%135;
 e.fx=(e.u()-.5)*7;e.fy=(e.u()-.5)*7;
 mj_forward(m,d);
}
void obs(Env& e,float* x){
 auto d=e.d;auto q=d->qpos;
 x[0]=(2*(q[3]*q[4]+q[5]*q[6])+e.bias[0]+.001*(e.u()-.5))*30;
 x[1]=(2*(q[3]*q[5]-q[4]*q[6])+e.bias[1]+.001*(e.u()-.5))*30;
 for(int k=0;k<2;k++){x[2+k]=(d->sensordata[3+k]+.016*(e.u()-.5))*1.6;x[4+k]=e.a[k];}
 // Measured knee and pitch velocities, reduced in left/right and front/back pairs.
 x[6]=x[7]=0;
 for(int l=0;l<4;l++){
  double v=d->qvel[8+l*3]*.11;
  x[6]+=(l%2?-1:1)*v;x[7]+=(l>=2?-1:1)*v;
 }
 const double* ref=bank+(e.row*1248+2*e.t)*27;
 for(int l=0;l<4;l++){
   x[8+2*l]=(ref[3*l+1]-.72)*3;
   x[9+2*l]=(ref[3*l+2]+1.22)*6;
 }
 x[16]=e.leg/8.;x[17]=e.rate;
 for(int k=0;k<18;k++)x[k]=clip(x[k],4.);
}
API int start(int n,double* q,double* refs,float* out,int seed){
 if(mj_version()!=mjVERSION_HEADER)return -1;
 omp_set_num_threads(12);
 initq=q;bank=refs;N=n;env.resize(n);
 for(int j=0;j<48;j++){
  char filename[100],err[2000];sprintf_s(filename,"worlds/%d.xml",j);
  auto m=model[j]=mj_loadXML(filename,nullptr,err,2000);
  if(!m){printf("%s\n",err);return -2;}
  if(m->nu!=12||m->nq!=19||m->nv!=18||m->nsensordata!=6)return -3;
 }
 // Allocate separate state for every model topology in use via reset on change.
 #pragma omp parallel for
 for(int i=0;i<n;i++){auto& e=env[i];e.rng.seed(seed+317*i);reset(e);obs(e,out+18*i);}
 return 0;
}
API void advance(float* action,float* out,float* reward,float* done,float* info){
 #pragma omp parallel for schedule(dynamic,8)
 for(int i=0;i<N;i++){
  auto& e=env[i];auto d=e.d;auto m=e.m;
  double cost=0,slew=0,torqu=0;
  double target[3]={clip(action[3*i],1.),clip(action[3*i+1],1.),clip(action[3*i+2],1.)};
  for(int k=0;k<2;k++)slew+=sq(target[k]-e.a[k]);
  if(e.t==e.push){d->xfrc_applied[6]=e.fx;d->xfrc_applied[7]=e.fy;}
  if(e.t==e.push+5)d->xfrc_applied[6]=d->xfrc_applied[7]=0;
  const double* p=nullptr;
  for(int r=0;r<10;r++){
   for(int k=0;k<2;k++)e.a[k]+=.008*(target[k]-e.a[k]);
   e.rate+=.025*(target[2]-e.rate);
   e.leg=min(6.,max(-12.,e.leg+.036*e.rate));
   int j=max(0,e.t*10+r-e.delay);
   p=bank+(e.row*1248+j/5)*27;
   double f=(j%5+1)*.2;
   for(int l=0;l<4;l++){
    double dz=e.leg+(l%2?-6.:6.)*e.a[0]+(l>=2?6.:-6.)*e.a[1];
    for(int k=0;k<3;k++){
     int u=3*l+k,joint=J[u];
     double v=d->qvel[joint-1];
     double err=p[u]*(1-f)+p[u+12]*f+dz*(k==1?-.010:k==2?.019:0)-d->qpos[joint];
     double tr=e.kp*(err-clip(err,e.gap))-.5*v;
     double lim=tr*v>0?max(0.,min(1.6,2.94*(1-abs(v)/4.712389))):1.6;
     d->ctrl[u]=clip(tr,lim);
     torqu+=sq(d->ctrl[u])+20*sq(max(0.,abs(d->ctrl[u])-.82));
    }
   }
   mj_step(m,d);
  }
  auto q=d->qpos,v=d->qvel;
  double ts=4*(sq(q[4])+sq(q[5])),gs=sq(v[3])+sq(v[4]);
  double c=1-2*(sq(q[5])+sq(q[6])),s=2*(q[3]*q[6]+q[4]*q[5]);
  double vs=sq(c*v[0]+s*v[1]-p[24])+sq(-s*v[0]+c*v[1]-p[25])+.02*sq(v[5]-p[26]);
  // Smooth motion of the body reference. Convert angular rates to an equivalent
  // linear velocity at a 100 mm lever arm. No world height tracking term.
  double acceleration=0,jerk=0;
  for(int k=0;k<6;k++){
   double vel=v[k]*(k<3?1.:.10);
   double raw=(vel-e.past[k])*100.;
   double change=.29*(raw-e.filtered[k]);
   e.past[k]=vel;e.filtered[k]+=change;
   acceleration+=sq(e.filtered[k]);jerk+=sq(change);
  }
  cost=1.65*log1p(1.8*acceleration)+1.05*log1p(12*jerk)
       +.35*log1p(4000*ts)+.30*log1p(14*gs)+.8*log1p(240*vs)
       +.025*torqu+.62*slew+.25*sq(target[2]-e.rate)+.05*(sq(target[0])+sq(target[1]));
  bool fail=ts>.12||q[2]<-.10||!isfinite(cost);
  reward[i]=fail?-10.f:float(1.-cost);done[i]=0;
  info[4*i]=ts;info[4*i+1]=gs;info[4*i+2]=vs;info[4*i+3]=fail;
  e.t++;
  if(fail||e.t>=e.horizon){
   done[i]=1;
   // Payload and floor variants differ in mjData layout.
   mj_deleteData(e.d);e.d=nullptr;reset(e);
  }
  obs(e,out+18*i);
 }
}

