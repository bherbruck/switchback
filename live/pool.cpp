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
const int J[]={7,8,9,11,12,13,15,16,17,19,20,21};
double sq(double x){return x*x;}
double lim(double x,double l,double h){return min(max(x,l),h);}
API int start(){
 char e[1000];M=mj_loadXML("robot.xml",nullptr,e,1000);if(!M){puts(e);return 0;}
 omp_set_num_threads(14);
 for(int i=0;i<16;i++)D[i]=mj_makeData(M);
 return M->nq;
}
void reset(mjData *d,double* a){
 mj_resetData(M,d);copy(a,a+23,d->qpos);copy(a+23,a+45,d->qvel);mj_forward(M,d);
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
 copy(d->qpos,d->qpos+23,y);copy(d->qvel,d->qvel+22,y+23);
 copy(d->site_xpos,d->site_xpos+3,y+45);
 copy(d->subtree_com+3,d->subtree_com+6,y+48);
 for(int k=0;k<4;k++)copy(d->geom_xpos+18+15*k,d->geom_xpos+21+15*k,y+51+k*3);
 copy(d->ctrl,d->ctrl+12,y+63);
 y[75]=0;y[76]=1;
 for(int h: {12,13,14,15,17,18,19,20}){
 auto R=d->geom_xmat+9*h;auto b=M->geom_size+3*h;
 y[76]=min(y[76],d->geom_xpos[3*h+2]-abs(R[6])*b[0]-abs(R[7])*b[1]-abs(R[8])*b[2]);
 }
 for(int j=0;j<d->ncon;j++){
 auto c=d->contact[j];int a=c.geom[0],b=c.geom[1];
 if(a==0&&(b%5==1&&b>1))y[75]+=(1<<((b-6)/5));
 }
}
API void evals(int n,int T,int stride,double *a,double *u,double *out){
 #pragma omp parallel for schedule(dynamic,1)
 for(int i=0;i<n;i++){
 mjData *d=D[omp_get_thread_num()];reset(d,a+i*45);
 double *p=u+T*i*12,*o=out+((T+stride-1)/stride)*80*i;
 int sat=0;double sat2=0;double danger=0;
 for(int r=0;r<T;r++){
 sat+=advance1(d,p);p+=12;
 for(int j=0;j<12;j++)sat2+=sq(max(0.,abs(d->ctrl[j])-.90));
 for(int k=0;k<d->ncon;k++){auto c=d->contact[k];if(c.geom[0]!=0||c.geom[1]<=1||c.geom[1]%5!=1)danger+=1;}
 if((r+1)%stride==0||r==T-1){
 state(d,o);o[77]=sat;o[78]=sat2;o[79]=danger;o+=80;sat=0;sat2=0;danger=0;}
 }
 }
}


