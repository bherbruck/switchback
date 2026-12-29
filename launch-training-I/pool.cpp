#include <cstring>
#include <mujoco/mujoco.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>
#include <omp.h>
using namespace std;
#define API extern "C" __declspec(dllexport)
mjModel *M;
mjData *D[64];
const int J[]={7,8,9,10,11,12,13,14,15,16,17,18};
double sq(double x){return x*x;}
double lim(double x,double l,double h){return min(max(x,l),h);}
API int start(char *file){
 char e[1000];M=mj_loadXML(file,nullptr,e,1000);if(!M){puts(e);return 0;}
 omp_set_num_threads(14);
 for(int i=0;i<16;i++)D[i]=mj_makeData(M);
 return M->nq;
}
void reset(mjData *d,double* a){
 mj_resetData(M,d);copy(a,a+19,d->qpos);copy(a+19,a+37,d->qvel);mj_forward(M,d);
}
int advance1(mjData *d,double *u){
 int hit=0;
 for(int k=0;k<12;k++){
 int j=J[k];double v=d->qvel[j-1],x=30*(u[k]-d->qpos[j])-.5*v;
 double b=x*v>0?lim(2.94*(1.-abs(v)/4.712389),0.,1.6):1.6;
 d->ctrl[k]=lim(x,-b,b);if(abs(x)>b+.000001)hit++;
 }
 mj_step(M,d);return hit;
}
void state(mjData*d,double* y){
 copy(d->qpos,d->qpos+19,y);copy(d->qvel,d->qvel+18,y+19);
}
API void evals(int n,int T,int stride,double *a,double *u,double *out){
 #pragma omp parallel for schedule(dynamic,1)
 for(int i=0;i<n;i++){
 mjData *d=D[omp_get_thread_num()];reset(d,a+i*37);
 double *p=u+T*i*12,*o=out+((T+stride-1)/stride)*37*i;

 double loss=0;for(int r=0;r<T;r++){
 advance1(d,p);p+=12;
 for(int j=0;j<d->ncon;j++){
 auto a=d->contact[j];
 int g=a.geom[1];
 const char* name=M->names+M->name_geomadr[g];
 if(!name||!strstr(name,"toe"))loss+=.002+.005*abs(a.dist*1000.);
 }

 if((r+1)%stride==0||r==T-1){
 state(d,o);o[0]=loss;o+=37;}
 }
 }
}
