#include "pool.cpp"
struct Gait {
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

API void dynamic(int n,int T,double *a,double*b,double*x,double *params,double *tests,double *out){
 #pragma omp parallel for schedule(dynamic,1)
 for(int i=0;i<n;i++){
  mjData*d=D[omp_get_thread_num()];reset(d,x);
  Gait g;double u[12],*k=params+32*i,*cmd=tests+3*i,*o=out+10*i;
  double startYaw=atan2(-d->xmat[10],d->xmat[13]),dir=startYaw,err=0,prev=startYaw,ang=0,lastx=d->subtree_com[3],lasty=d->subtree_com[4],dx=0,dy=0,goal=0,goalx=0,goaly=0,score=0,clip=0,cost=0,peak=0;
  double v=.115,r=0,l=0;
  for(int t=0;t<T;t++){
   if(t%5==0){
    v+=(cmd[0]-v)*.033;r+=(cmd[1]-r)*.033;l+=(cmd[2]-l)*.033;
    double yaw=atan2(-d->xmat[10],d->xmat[13]);
    ang+=sin(yaw-prev);prev=yaw;
    goal+=.005*r*.48;goalx+=.005*(v*.73+.031);goaly+=.005*l*.044;
    err=lim(err+ .005*r*.48-(ang-dir+startYaw),-.29,.29);
    dir=ang+startYaw;
    double slow=(.115-v)/.16;
    g.act(d,u,a,b,t*.001,1,v,k,-err,slow,r,l);
    double pitch=abs(g.state[0]);peak=max(peak,pitch);
    if(pitch>.41||abs(g.state[5])>.48||d->subtree_com[5]<.17){score+=10*(1.+double(T-t)/T);break;}
    double X=d->subtree_com[3],Y=d->subtree_com[4];
    dx+=(X-lastx)*cos(yaw)+(Y-lasty)*sin(yaw);
    dy+=(Y-lasty)*cos(yaw)-(X-lastx)*sin(yaw);lastx=X;lasty=Y;
    cost+=5.*(sq(pitch/.095)+sq(g.state[5]/.1)*.28+sq((ang-goal)/.19)+sq((dx-goalx)/.041)+sq((dy-goaly)/.035));
   }
   clip+=advance1(d,u);
   for(int j=0;j<d->ncon;j++){if(contactFoot(d->contact[j])<2)score+=.1;}
  }
  o[0]=score+(cost+.19*clip)/T;o[1]=dx;o[2]=dy;o[3]=ang;o[4]=goalx;o[5]=goaly;o[6]=goal;o[7]=clip;o[8]=peak;o[9]=score;
 }
}
