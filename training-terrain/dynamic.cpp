#include <mujoco/mujoco.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>
#include <omp.h>
using namespace std;
#define API extern "C" __declspec(dllexport)
mjModel *models[80];
thread_local mjModel *M;
mjData *D[64];
constexpr int NQ=19,NV=18,STATE=NQ+NV;
thread_local int toe[4],ground;
vector<int> rearBoxes;
int contactFoot(const mjContact& c){
 int h=c.geom[0]==ground?c.geom[1]:c.geom[1]==ground?c.geom[0]:-1;
 for(int k=0;k<4;k++)if(h==toe[k])return k;
 return -1;
}
double sq(double x){return x*x;}
double lim(double x,double l,double h){return min(max(x,l),h);}
API int start(int n,char* name){
 char e[1000];M=mj_loadXML(name,nullptr,e,1000);if(!M){puts(e);return 0;}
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

struct Gait {
 double *w;
 double vel=0, acc=0, time=0,dir=0, filt=0, yaw0=0;
 double state[10]={};
 void act(mjData *d,double *u,double *a,double *b,double t,double ramp,double speed,double *k,double yawerr,double slow,double yawcmd,double lat){
 // act on system angular momentum about foot midpoint and relative position
 mj_subtreeVel(M,d);
 auto pos=d->geom_xpos; auto com=d->subtree_com+3;auto v=d->subtree_linvel+3;auto H=d->subtree_angmom+3;
 auto R=d->xmat+9;auto q=d->qpos;
 double yaw=atan2(-R[1],R[4]),c=cos(yaw),s=sin(yaw);
 auto left=pos+3*toe[2],right=pos+3*toe[3];
 double dx=com[0]-(left[0]+right[0])*.5,dy=com[1]-(left[1]+right[1])*.5;
 double X=dx*c+dy*s,Y=-dx*s+dy*c;
 double z=com[2];
 double V=v[0]*c+v[1]*s+(H[1]*c-H[0]*s)/(.42)-X*v[2]/.263;
 double p=atan2(R[6],R[8])-1.0978306882658972;
 double spin=-d->qvel[4],roll=R[7],rr=d->qvel[3]*.456+d->qvel[5]*.89;
 double phase=t*3.141592653589793/a[0],S=sin(phase),C=cos(phase);
 double latV=-v[0]*s+v[1]*c-(H[0]*c+H[1]*s)/.42;
 double yawrate=d->qvel[3]*.89-d->qvel[5]*.456;
 double dz=left[2]-right[2];
 double cp=X+V*a[1]+p*a[2];
 double request=a[3]*(cp-a[4]*speed)+speed+a[5]*p+a[6]*spin;
 vel+=lim(.005/a[7],0.,1.)*(lim(request,-.31,.31)-vel);
 double stride=vel*a[0]*.5*ramp;
 double turn=lim(a[8]*yawerr+a[9]*Y+a[10]*roll+a[11]*rr,-.009,.009);
 double x1=slow*(k[0]*C+k[1]*S)+stride*(-C+a[12]*S)+ramp*(a[13]*C+a[14]*S)+turn;
 double z1=slow*(k[2]*S+k[3]*C)+ramp*(a[15]*S+a[16]*C+a[17]*sin(phase*3)+a[18]*cos(phase*3))+a[19]+a[20]*roll+a[21]*rr;
 double z2=ramp*(a[22]*cos(2*phase)+a[23]*sin(2*phase))+lim(a[24]*p+a[25]*V,-.009,.009);
 double x2=slow*(k[4]+k[5]*cos(2*phase)+k[6]*sin(2*phase))+ramp*(a[26]*cos(2*phase)+a[27]*sin(2*phase))+lim(a[28]*p+a[29]*V,-.009,.009);
 z2+=slow*(k[7]+k[8]*cos(2*phase)+k[9]*sin(2*phase));
 double lr=0;
 double ramp2=lim((t-.06)*4.,0.,1.);
 double vdev=V-speed,st=sin(phase*2),ct=cos(phase*2);
 double sidecp=Y+.16*latV;
 x1+=ramp2*(w[0]*S+w[1]*C+w[2]*yawerr+w[3]*Y+w[4]*roll+w[5]*rr+w[6]*latV);
 z1+=ramp2*(w[7]*S+w[8]*C+w[9]*roll+w[10]*rr+w[11]*latV+w[12]*Y+w[13]*dz);
 x2+=ramp2*(w[14]+w[15]*ct+w[16]*st+w[17]*p+w[18]*vdev+w[19]*spin);
 z2+=ramp2*(w[20]+w[21]*ct+w[22]*st+w[23]*p+w[24]*vdev);
 lr+=ramp2*(w[25]*S+w[26]*C+w[27]*roll+w[28]*rr+w[29]*sidecp);

 for(int i=0;i<2;i++){
  double *q=k+10+10*i;double cmd=i?lat:yawcmd;
  x1+=cmd*q[0];
  x2+=cmd*(q[1]*C+q[2]*S);
  z1+=cmd*q[3];
  z2+=cmd*(q[4]*C+q[5]*S);
  lr+=cmd*(q[6]*C+q[7]*S);
 }
 for(int j=0;j<2;j++){
  int side=1-2*j;double x=x2+x1*side,zz=z2+z1*side;
  u[3*j]=k[19]*yawcmd+k[29]*lat+b[3*j]+side*(a[30]*p+a[31]*V)+ramp*(a[32]*S+a[33]*C);
  u[3*j+1]=b[3*j+1]+a[34]*p+a[35]*V+side*ramp*(a[36]*S+a[37]*C);
  u[3*j+2]=b[3*j+2]+a[38]*p+a[39]*V;
  u[6+3*j]=side*lr+k[18]*yawcmd+k[28]*lat+slow*(k[30]*S+k[31]*C)+b[6+3*j]+side*(a[40]*p+a[41]*V)+ramp*(a[42]*S+a[43]*C);
  u[7+3*j]=b[7+3*j+1-1]-10.9758726*x+8.39538458*zz;
  u[8+3*j]=b[8+3*j]+9.95983344*x-20.7327331*zz;
 }
 state[0]=p;state[1]=V;state[2]=X;state[3]=vel;state[4]=yaw;state[5]=roll;state[6]=Y;state[7]=x1;state[8]=z1;state[9]=rr;
 }
};

API void run(int n,int T,int start,double *a,double*b,double*x,double *k,double *weights,int *env,double *out){
 #pragma omp parallel
 {
 int id=omp_get_thread_num();mjData* d=nullptr;mjModel* prevM=nullptr;
 #pragma omp for schedule(dynamic,1)
 for(int i=0;i<n;i++){
 M=models[env[i]];
 if(M!=prevM){if(d)mj_deleteData(d);d=mj_makeData(M);prevM=M;
 const char *names[]={"FLtoe","FRtoe","RLtoe","RRtoe"};
 for(int j=0;j<4;j++)toe[j]=mj_name2id(M,mjOBJ_GEOM,names[j]);}
 double*xx=x+40*i;
 reset(d,xx);
 Gait g;g.w=weights+30*i;
 double u[12],*o=out+8*i;
 double err=xx[38],prev=xx[39],ang=0,dx=0,dy=0,cost=0,peak=0,peakr=0;
 g.vel=xx[37];
 double x0=d->subtree_com[3],y0=d->subtree_com[4];int t;
 for(t=0;t<T;t++){
  if(t%5==0){
   double yaw=atan2(-d->xmat[10],d->xmat[13]);
   ang+=sin(yaw-prev);err=lim(err-sin(yaw-prev),-.29,.29);prev=yaw;
   double tau=(start+t)*.001;
   g.act(d,u,a,b,tau,min(1.,(tau+.04)/.19),.115,k,-err,0,0,0);
   double pitch=abs(g.state[0]),roll=abs(g.state[5]);peak=max(peak,pitch);peakr=max(peakr,roll);
   dx=d->subtree_com[3]-x0;dy=d->subtree_com[4]-y0;
   if(pitch>.28||roll>.34||d->subtree_com[5]<.17)break;
   cost+=5.*(min(3.,sq(pitch/.07))+.55*min(4.,sq(roll/.085))+.35*min(6.,sq(ang/.25))+
    .45*min(4.,sq((dx-.00011*t)/.077))+.35*min(5.,sq(dy/.065))+.1*min(3.,sq((g.state[1]-.115)/.14)));
  }
  advance1(d,u);
#ifdef PENALIZE_CONTACT
  for(int z=0;z<d->ncon;z++){
   auto &c=d->contact[z];
   if(c.geom[0]!=toe[2]&&c.geom[0]!=toe[3]&&c.geom[1]!=toe[2]&&c.geom[1]!=toe[3])
    cost+=35*(1+max(0.,-1000*c.dist));
  }
#endif
 }
 o[0]=t;o[1]=dx;o[2]=dy;o[3]=peak;o[4]=peakr;o[5]=cost/max(1,t);o[6]=ang;o[7]=g.vel;
 }
 if(d)mj_deleteData(d);
 }
}
