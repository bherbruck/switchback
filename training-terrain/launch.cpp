#include "dynamic.cpp"

API void launch(int n,int T,double *a,double*b,double*x,double *k,double *weights,int *env,double *out,double *seq,int pop){
 #pragma omp parallel
 {
 mjData* d=nullptr;mjModel* prevM=nullptr;
 #pragma omp for schedule(dynamic,1)
 for(int i=0;i<n;i++){
 M=models[env[i]];
 if(M!=prevM){if(d)mj_deleteData(d);d=mj_makeData(M);prevM=M;
 const char *names[]={"FLtoe","FRtoe","RLtoe","RRtoe"};
 for(int j=0;j<4;j++)toe[j]=mj_name2id(M,mjOBJ_GEOM,names[j]);}
 reset(d,x+37*i);
 Gait g;g.w=weights;
 double u[12],*o=out+8*i;
 double err=0,ang=0,dx=0,dy=0,cost=0,peak=0,peakr=0;
 double *tr=seq+(i%pop)*960*12;
 for(int j=0;j<960;j++){advance1(d,tr+12*j);}
 double init=atan2(d->xmat[15],d->xmat[17])-1.076,prev=atan2(-d->xmat[10],d->xmat[13]);
 double x0=d->subtree_com[3],y0=d->subtree_com[4];int t;
 for(t=0;t<T;t++){
  if(t%5==0){
   double yaw=atan2(-d->xmat[10],d->xmat[13]);
   ang+=sin(yaw-prev);err=lim(err-sin(yaw-prev),-.29,.29);prev=yaw;
   double tau=t*.001;
   g.act(d,u,a,b,tau,min(1.,(tau+.04)/.19),.115,k,-err,0,0,0);
   double pitch=abs(g.state[0]),roll=abs(g.state[5]);peak=max(peak,pitch);peakr=max(peakr,roll);
   dx=d->subtree_com[3]-x0;dy=d->subtree_com[4]-y0;
   if(pitch>.26||roll>.29||d->subtree_com[5]<.17)break;
   cost+=5.*(sq(pitch/.04)+.5*sq(roll/.045)+.12*sq(ang/.16)+sq((dx-.0001*t)/.042)+.45*sq(dy/.038)+.09*sq((g.state[1]-.115)/.14));
  }
  advance1(d,u);
 }
 o[0]=t;o[1]=dx;o[2]=dy;o[3]=peak;o[4]=peakr;o[5]=cost/max(1,t);o[6]=ang;o[7]=init;
 }
 if(d)mj_deleteData(d);
 }
}
