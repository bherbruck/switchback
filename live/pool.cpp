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
constexpr int NQ=19,NV=18,STATE=NQ+NV;
int toe[4],ground;
vector<int> rearBoxes;
int contactFoot(const mjContact& c){
 int h=c.geom[0]==ground?c.geom[1]:c.geom[1]==ground?c.geom[0]:-1;
 for(int k=0;k<4;k++)if(h==toe[k])return k;
 return -1;
}
double sq(double x){return x*x;}
double lim(double x,double l,double h){return min(max(x,l),h);}
API int start(){
 char e[1000];M=mj_loadXML("robot.xml",nullptr,e,1000);if(!M){puts(e);return 0;}
 if(M->nq!=NQ||M->nv!=NV||M->nu!=12||mj_version()!=mjVERSION_HEADER)return 0;
 ground=mj_name2id(M,mjOBJ_GEOM,"ground");
 if(ground<0)return 0;
 const char *names[]={"FLtoe","FRtoe","RLtoe","RRtoe"};
 for(int k=0;k<4;k++){
   toe[k]=mj_name2id(M,mjOBJ_GEOM,names[k]);
   if(toe[k]<0)return 0;
 }
 for(int h=0;h<M->ngeom;h++){
   if(M->name_geomadr[h]<0)continue;
   const char *name=M->names+M->name_geomadr[h];
   if(M->geom_type[h]==mjGEOM_BOX&&name[0]=='R'&&(name[1]=='L'||name[1]=='R'))rearBoxes.push_back(h);
 }
 if(rearBoxes.empty())return 0;
 omp_set_num_threads(14);
 for(int i=0;i<16;i++)D[i]=mj_makeData(M);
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
void state(mjData*d,double* y){
 // Keep telemetry offsets 45 through 79 stable for the CMA-ES objectives.
 copy(d->qpos,d->qpos+NQ,y);copy(d->qvel,d->qvel+NV,y+NQ);
 fill(y+STATE,y+45,0.);
 copy(d->site_xpos,d->site_xpos+3,y+45);
 copy(d->subtree_com+3,d->subtree_com+6,y+48);
 for(int k=0;k<4;k++)copy_n(d->geom_xpos+3*toe[k],3,y+51+k*3);
 copy(d->ctrl,d->ctrl+12,y+63);
 y[75]=0;y[76]=1;
 for(int h:rearBoxes){
 auto R=d->geom_xmat+9*h;auto b=M->geom_size+3*h;
 y[76]=min(y[76],d->geom_xpos[3*h+2]-abs(R[6])*b[0]-abs(R[7])*b[1]-abs(R[8])*b[2]);
 }
 for(int j=0;j<d->ncon;j++){
 int leg=contactFoot(d->contact[j]);
 if(leg>=0)y[75]=int(y[75])|(1<<leg);
 }
}
API void evals(int n,int T,int stride,double *a,double *u,double *out){
 #pragma omp parallel for schedule(dynamic,1)
 for(int i=0;i<n;i++){
 mjData *d=D[omp_get_thread_num()];reset(d,a+i*STATE);
 double *p=u+T*i*12,*o=out+((T+stride-1)/stride)*80*i;
 int sat=0;double sat2=0;double danger=0;
 for(int r=0;r<T;r++){
 sat+=advance1(d,p);p+=12;
 for(int j=0;j<12;j++)sat2+=sq(max(0.,abs(d->ctrl[j])-.90));
 for(int k=0;k<d->ncon;k++){if(contactFoot(d->contact[k])<0)danger+=1;}
 if((r+1)%stride==0||r==T-1){
 state(d,o);o[77]=sat;o[78]=sat2;o[79]=danger;o+=80;sat=0;sat2=0;danger=0;}
 }
 }
}


