import ref from './reference.json' with {type:'json'}
const clip=(x,m)=>Math.min(m,Math.max(-m,x))
// Follow the successful pitch and momentum trace with symmetric rear leg adjustments.
function observe(s){
 const {M,d,toes}=s
 s.mj.mj_subtreeVel(M,d)
 const r=d.xmat,h=Math.atan2(-r[10],r[13]),c=Math.cos(h),a=Math.sin(h)
 const l=toes[2]*3,b=toes[3]*3,p=d.geom_xpos,o=d.subtree_com,v=d.subtree_linvel,H=d.subtree_angmom
 const x=c*(o[3]-(p[l]+p[b])/2)+a*(o[4]-(p[l+1]+p[b+1])/2)
 const V=v[3]*c+v[4]*a+(H[4]*c-H[3]*a)/.42-x*v[5]/.263
 return [x,V,Math.atan2(r[15],r[17]),-d.qvel[4]]
}
export function adjust(h,s,w){
 const t=h.count
 if(t<320)return
 if(t%10===0){
  const x=observe(s),[dx,dv,dp,ds]=x.map((v,j)=>v-ref[t/10][j])
  const zone=t<590?0:t<840?1:t<1030?2:3,i=zone*6
  const u=clip((w[i]||0)*.055+dx*w[i+1]*3+dv*w[i+2]*.55+dp*w[i+3]+ds*w[i+4]*.05,.23)
  h.f=(h.f||0)*.5+.5*u
  h.k=(h.k||0)*.5+.5*(u*w[i+5])
 }
 const early=Math.max(0,1-Math.abs(t-460)/140)
 const late=Math.max(0,1-Math.abs(t-650)/170)
 for(const j of [1,4]){
  h.u[j]=Math.min(1.54,Math.max(-.48,h.u[j]+.10*(early*w[24]+late*w[25])))
  h.u[j+1]=Math.min(-.025,Math.max(-2.02,h.u[j+1]+.10*(early*w[26]+late*w[27])))
 }
 const r=Math.min(1,(t-320)/42,(1200-t)/72)
 for(const j of [7,10]){
  h.u[j]=Math.min(1.54,Math.max(-.48,h.u[j]+r*h.f))
  h.u[j+1]=Math.min(-.025,Math.max(-2.02,h.u[j+1]+r*h.k+.08*(early*w[28]+late*w[29])))
 }
}
