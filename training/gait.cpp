#include "pool.cpp"
struct Gait {
 double vel=0, acc=0, time=0,dir=0, filt=0, yaw0=0;
 double state[10]={};
 void act(mjData *d,double *u,double *a,double *b,double t,double ramp,double speed){
 // act on system angular momentum about foot midpoint and relative position
 mj_subtreeVel(M,d);
 auto pos=d->geom_xpos; auto com=d->subtree_com+3;auto v=d->subtree_linvel+3;auto H=d->subtree_angmom+3;
 auto R=d->xmat+9;auto q=d->qpos;
 double yaw=atan2(-R[1],R[4]),c=cos(yaw),s=sin(yaw);
 double dx=com[0]-(pos[48]+pos[63])*.5,dy=com[1]-(pos[49]+pos[64])*.5;
 double X=dx*c+dy*s,Y=-dx*s+dy*c;
 double z=com[2];
 double V=v[0]*c+v[1]*s+(H[1]*c-H[0]*s)/(.42)-X*v[2]/.263;
 double p=atan2(R[6],R[8])-1.0978306882658972;
 double spin=-d->qvel[4],roll=R[7],rr=d->qvel[3]*.456+d->qvel[5]*.89;
 double phase=t*3.141592653589793/a[0],S=sin(phase),C=cos(phase);
 double cp=X+V*a[1]+p*a[2];
 double request=a[3]*(cp-a[4]*speed)+speed+a[5]*p+a[6]*spin;
 vel+=lim(.005/a[7],0.,1.)*(lim(request,-.31,.31)-vel);
 double stride=vel*a[0]*.5*ramp;
 double turn=lim(a[8]*yaw+a[9]*Y+a[10]*roll+a[11]*rr,-.009,.009);
 double x1=stride*(-C+a[12]*S)+ramp*(a[13]*C+a[14]*S)+turn;
 double z1=ramp*(a[15]*S+a[16]*C+a[17]*sin(phase*3)+a[18]*cos(phase*3))+a[19]+a[20]*roll+a[21]*rr;
 double z2=ramp*(a[22]*cos(2*phase)+a[23]*sin(2*phase))+lim(a[24]*p+a[25]*V,-.009,.009);
 double x2=ramp*(a[26]*cos(2*phase)+a[27]*sin(2*phase))+lim(a[28]*p+a[29]*V,-.009,.009);
 for(int j=0;j<2;j++){
  int side=1-2*j;double x=x2+x1*side,zz=z2+z1*side;
  u[3*j]=b[3*j]+side*(a[30]*p+a[31]*V)+ramp*(a[32]*S+a[33]*C);
  u[3*j+1]=b[3*j+1]+a[34]*p+a[35]*V+side*ramp*(a[36]*S+a[37]*C);
  u[3*j+2]=b[3*j+2]+a[38]*p+a[39]*V;
  u[6+3*j]=b[6+3*j]+side*(a[40]*p+a[41]*V)+ramp*(a[42]*S+a[43]*C);
  u[7+3*j]=b[7+3*j+1-1]-10.9758726*x+8.39538458*zz;
  u[8+3*j]=b[8+3*j]+9.95983344*x-20.7327331*zz;
 }
 state[0]=p;state[1]=V;state[2]=X;state[3]=vel;state[4]=yaw;state[5]=roll;state[6]=Y;state[7]=x1;state[8]=z1;state[9]=rr;
 }
};
API void walks(int n,int T,double *a,double *b,double *x,double speed,double *out){
 #pragma omp parallel for schedule(dynamic,1)
 for(int i=0;i<n;i++){
 mjData*d=D[omp_get_thread_num()];reset(d,x+45*i);
 Gait g; double u[12];int hits=0;double energy=0;int danger=0;
 for(int k=0;k<T;k++){
  double t=k*.001;
  if(k%5==0)g.act(d,u,a+44*i,b,t,min(1.,(t+.04)/.19),speed);
  hits+=advance1(d,u);
  for(int j=0;j<12;j++)energy+=sq(max(0.,abs(d->ctrl[j])-.9));
  for(int j=0;j<d->ncon;j++){int h=d->contact[j].geom[1];if(d->contact[j].geom[0]!=0||(h!=16&&h!=21))danger++;}
  if(k%10==9){
   double *o=out+90*(i*(T/10)+k/10);
   state(d,o);o[77]=hits;o[78]=energy;o[79]=danger;hits=0;energy=0;danger=0;copy(g.state,g.state+10,o+80);
   if(abs(g.state[0])>.62||abs(g.state[5])>.6||o[50]<.14){
    for(int l=k+10;l<T;l+=10){copy(o,o+90,o+90);o+=90;}
    break;
   }
  }
 }
 }
}

