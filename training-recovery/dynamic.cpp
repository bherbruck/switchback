#include <mujoco/mujoco.h>
#include <algorithm>
#include <cmath>
#include <cstdio>

#include <omp.h>
using namespace std;
#define API extern "C" __declspec(dllexport)
mjModel *models[255];
thread_local mjModel *M;

constexpr int NQ=19,NV=18,STATE=NQ+NV;
double lim(double x,double l,double h){return min(max(x,l),h);}
API int start(int n,char* name){
 if(n<0||n>=255)return 0;
 char e[1000];M=mj_loadXML(name,nullptr,e,1000);if(!M){puts(e);return 0;}
 if(M->nq!=NQ||M->nv!=NV||M->nu!=12||mj_version()!=mjVERSION_HEADER)return 0;
 omp_set_num_threads(14);
 models[n]=M;
 return M->nq;
}
void reset(mjData *d,double* a){
 mj_resetData(M,d);copy(a,a+NQ,d->qpos);copy(a+NQ,a+STATE,d->qvel);mj_forward(M,d);
}
int advance1(mjData *d,double *u){
 int hit=0;
 for(int k=0;k<12;k++){
 int j=7+k;double v=d->qvel[j-1],x=30*(u[k]-d->qpos[j])-.5*v;
 double b=x*v>0?lim(2.94*(1.-abs(v)/4.712389),0.,1.6):1.6;
 d->ctrl[k]=lim(x,-b,b);if(abs(x)>b+.000001)hit++;
 }
 mj_step(M,d);return hit;
}

API void evals(int n,int T,int stride,int K,double *x,int *env,double *plans,double *out,double *trace){
 #pragma omp parallel
 {
  mjData *d=nullptr;mjModel *last=nullptr;
  #pragma omp for schedule(dynamic,1)
  for(int i=0;i<n;i++){
   M=models[env[i]];
   if(M!=last){if(d)mj_deleteData(d);d=mj_makeData(M);last=M;}
   reset(d,x+i*37);
   double *r=out+i*47,*a=plans+i*K*13;
   double depth=0,peak=-2,roll=0,best=-2,avg=0,tail=0,sum=0,rate=0,fast=0;int j=0;
   for(int t=0;t<T;t++){
    while(j+1<K&&t>=a[j*13])j++;
    advance1(d,a+j*13+1);
    for(int k=0;k<d->ncon;k++)depth=max(depth,-1000*d->contact[k].dist);
    auto R=d->xmat;auto v=d->qvel;double up=R[17];
    if(up>peak){peak=up;roll=R[16];}
    avg+=up;
    if(t>=T-300)tail+=up;
    double tip=up+.075*(R[16]*v[3]-R[15]*v[4]);
    if(tip>best)best=tip;
    rate=max(rate,abs(v[3]));
    if(stride&&(t+1)%stride==0){
     double *q=trace+(i*(T/stride)+t/stride)*6;
     q[0]=R[15];q[1]=R[16];q[2]=up;q[3]=v[3];q[4]=v[4];q[5]=d->subtree_com[5];
    }
   }
   r[0]=peak;r[1]=avg/T;r[2]=tail/300;r[3]=depth;r[4]=roll;r[5]=best;r[6]=rate;
   copy(d->xmat+15,d->xmat+18,r+7);copy(d->qpos,d->qpos+19,r+10);copy(d->qvel,d->qvel+18,r+29);
  }
  if(d)mj_deleteData(d);
 }
}
