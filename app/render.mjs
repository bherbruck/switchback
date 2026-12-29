import hoops from './hoops.json' with {type:'json'};
import {MeshoptDecoder} from 'meshoptimizer/decoder';
import {unzlibSync} from 'fflate';

// Coordinates match the MuJoCo scene. Matrix helpers use row-major storage on the CPU.
const ident = () => [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1];
function multiply(a,b){
 const out = new Float64Array(16);
 for(let i=0;i<4;++i)for(let j=0;j<4;++j)
  for(let k=0;k<4;++k)out[4*i+j]+=a[4*i+k]*b[4*k+j];
 return out;
}
const cross = ([a,b,c],[x,y,z]) => [b*z-c*y,c*x-a*z,a*y-b*x];
const dot = ([a,b,c],[x,y,z]) => a*x+b*y+c*z;
const unit = p => {const d=Math.hypot(...p);return p.map(v=>v/d)};
function view(eye,look){
 const back = unit(eye.map((x,i)=>x-look[i]));
 const side = unit(cross([0,0,1],back));
 const up = cross(back,side);
 return [...side,-dot(side,eye), ...up,-dot(up,eye), ...back,-dot(back,eye), 0,0,0,1];
}
function bodyToes(transforms){
 const result=new Float32Array(12);
 for(let j=0;j<4;j++){
  const x=j<2?.142:-.142, y=j%2===0?.12175:-.12175;
  for(let k=0;k<3;k++){
   const i=64*(j+1)+4*k;
   result[3*j+k]=transforms[i]*x+transforms[i+1]*y+transforms[i+2]*.013+transforms[i+3];
  }
 }
 return result;
}
const VS = `#version 300 es
layout(location=0) in vec3 vert;
uniform mat4 vp,M;
out vec3 P;
void main(){
 vec4 p=M*vec4(vert,1.); gl_Position=vp*p;P=p.xyz;
}`;
const FS = `#version 300 es
precision highp float;
precision highp sampler2DShadow;
in vec3 P;
uniform vec3 C;
uniform vec2 size;
uniform float scene;
uniform vec3 eye,light;
uniform mat4 L;
uniform sampler2DShadow sm;
uniform vec3 toes[4];
out vec4 c;
float shadow(vec3 p,float sz){
vec3 u=(L*vec4(p,1)).xyz*.5+.5;
if(max(abs(u.x-.5),abs(u.y-.5))>.49)return 1.;
float s=0.;
for(int i=0;i<14;i++){
float a=float(i)*2.4;
s+=texture(sm,vec3(u.xy+vec2(sin(a),cos(a))*sqrt(float(i)+.5)*sz,u.z-.00028));
}return s/14.;
}
void main(){
vec3 n=normalize(cross(dFdx(P),dFdy(P))),v=normalize(eye-P);
if(dot(n,v)<0.) n=-n;
float k=max(dot(n,light),0.);
float ground=float(C.r<0.);
float s=shadow(P+n*.00023,ground>.5?.0022:.00039);
vec3 col;
if(ground>.5){
vec2 coord=P.xy*10.;
vec2 line=abs(fract(coord-.5)-.5)/max(fwidth(coord),vec2(.0001));
float grid=1.-smoothstep(.15,1.1,min(line.x,line.y));
float amb=1.;
for(int i=0;i<4;i++){
float r=distance(P.xy,toes[i].xy);
amb*=1.-.73*exp(-r*r/.00033-abs(toes[i].z-.013-P.z)*78.);
}
float d=distance(P.xy,(toes[0].xy+toes[1].xy+toes[2].xy+toes[3].xy)*.25);
col=vec3(.050,.069,.091)*(1.+grid*.69)*(.54+.46*s)*amb*(1.-.64*exp(-d*d/.041));
col*=.44+.86*exp(-2.*d*d);
col*=clamp(1.+1.9*n.x-1.55*n.y,.56,1.54);
if(scene==1.){
 float stripe=1.-smoothstep(.003,.004,abs(abs(P.y)-.24));
 float tick=step(.5,fract(P.x*6.+P.y*7.))*step(.24,abs(P.y))*step(abs(P.y),.267);
 col=mix(col,vec3(.86,.43,.056),max(stripe,tick)*.85);
 col+=vec3(.014,.06,.085)*smoothstep(-.32,.32,P.y);
}
if(scene==3.){
 float h=P.z/.014;
 float contour=abs(fract(h*3.5+.5)-.5)/max(fwidth(h*3.5),.001);
 col*=mix(vec3(.5,.76,.99),vec3(1.5,1.52,1.15),clamp(.5+.7*h,0.,1.));
 col+=vec3(.04,.09,.09)*(1.-smoothstep(.0,1.,contour))*.63*smoothstep(.0001,.001,fwidth(h*3.5));
}
if(scene==4. || scene==5.){
 float lane=1.-smoothstep(.001,.003,abs(abs(P.y)-(scene==4.?.279:.46)));
 col+=lane*vec3(.13,.29,.32);
}

}else{
vec3 refl=reflect(-v,n);
float rim=pow(1.-max(0.,dot(n,v)),3.);
float strip=pow(max(0.,dot(refl,normalize(vec3(-.3,-.6,1.)))),14.);
float spec=pow(max(0.,dot(refl,light)),46.);
float sheen=smoothstep(.5,.98,abs(refl.y))*.45+strip*.68+spec*.72*s;
vec3 base=pow(C,vec3(2.2));
if(C.r>1.5){
 float stripe=step(.5,fract((P.x+P.y+P.z)*21.));
 base=vec3(.95,.34,.034);
 if(C.g>.5){
  base=vec3(.76,.13,.026);
  if(P.z>.096 && P.z<.126)base=mix(vec3(.033,.052,.072),vec3(.98,.72,.16),stripe);
  if(n.z>.9)base=vec3(.98,.31,.038);
 }else if(n.z>.7)base=mix(vec3(1.,.4,.014),vec3(.99,.84,.38),stripe);
}
col=base*(.36+.21*n.z+k*s*.77+max(0.,dot(n,normalize(vec3(1.,-.6,.05))))*.4);
col+=vec3(.85,.94,1.)*(sheen*(.035+base.g*.21)+rim*.19+(.5+.5*n.z)*.016);
col+=vec3(.65,.83,1.)*pow(max(dot(n,normalize(vec3(-.2,1.,.45))),0.),5.)*.1;
}
vec2 uv=gl_FragCoord.xy/size;
col=col/(1.+.15*col); col*=1.-.53*dot(uv-.5,uv-.5);
col*=1.-.7*smoothstep(.62,1.,uv.y); col*=.28+.72*smoothstep(.02,.31,uv.y);
c=vec4(pow(col,vec3(.45455)),1.);
}`;
const DEPTH_FS = `#version 300 es
precision highp float;
void main(){}`;
function program(gl,source) {
 const p=gl.createProgram();
 function attach(type,code){
  const shader=gl.createShader(type);
  gl.shaderSource(shader,code);gl.compileShader(shader);
  if(!gl.getShaderParameter(shader,gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(shader));
  gl.attachShader(p,shader);gl.deleteShader(shader);
 }
 attach(gl.VERTEX_SHADER,VS);attach(gl.FRAGMENT_SHADER,source);
 gl.linkProgram(p);
 if(!gl.getProgramParameter(p,gl.LINK_STATUS))throw new Error(gl.getProgramInfoLog(p));
 const o={program:p};
 for(const key of ['vp','M','L','scene','size','eye','light','toes','sm','C'])
  o[key]=gl.getUniformLocation(p,key);
 return o;
}

function makeBatch(gl,xyz,index,color,id){
 const vao=gl.createVertexArray();
 gl.bindVertexArray(vao);
 const vbo=gl.createBuffer(),ibo=gl.createBuffer();
 gl.bindBuffer(gl.ARRAY_BUFFER,vbo);
 gl.bufferData(gl.ARRAY_BUFFER,xyz,gl.STATIC_DRAW);
 gl.enableVertexAttribArray(0);
 gl.vertexAttribPointer(0,3,gl.FLOAT,false,0,0);
 gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,ibo);
 gl.bufferData(gl.ELEMENT_ARRAY_BUFFER,index,gl.STATIC_DRAW);
 gl.bindVertexArray(null);
 return {vao,color,id,count:index.length,dispose(){
  gl.deleteVertexArray(vao);gl.deleteBuffer(ibo);gl.deleteBuffer(vbo);
 }};
}

// The mesh stream stores local positions and triangle indices grouped by rigid body and finish.
function robotBatches(gl,bytes) {
 const src=unzlibSync(bytes),view=new DataView(src.buffer,src.byteOffset,src.byteLength);
 let pos=0;
 function read(){ const n=view.getUint32(pos,true);pos+=4;return n; }
 function section(n){const start=pos;pos+=n;return src.subarray(start,pos)}
 const result=[];
 for(let b=0;b<17;b++){
  let groups=read();
  for(let j=0;j<groups;++j){
   const c=read(),vertices=read(),count=read(),nv=read(),ni=read();
   const packed=new Uint16Array(vertices*4),index=new Uint32Array(count);
   MeshoptDecoder.decodeVertexBuffer(new Uint8Array(packed.buffer),vertices,8,section(nv));
   MeshoptDecoder.decodeIndexBuffer(new Uint8Array(index.buffer),count,4,section(ni));
   const xyz=new Float32Array(3*vertices);
   for(let i=0;i<vertices;i++){
    xyz[3*i]=(packed[4*i]-32768)*.000005;
    xyz[3*i+1]=(packed[4*i+1]-32768)*.000005;
    xyz[3*i+2]=packed[4*i+2]*.000005;
   }
   const color=[(c&255)/255,((c>>8)&255)/255,((c>>16)&255)/255];
   result.push(makeBatch(gl,xyz,index,color,b));
  }
 }
 if(pos!==src.byteLength)throw new Error("Invalid CAD mesh length");
 return result;
}
function groundBatches(gl,{side,z,grade,blocks=[]}){
 const n=side||2,r=side?2:18;
 const vert=new Float32Array(n*n*3),idx=new Uint32Array((n-1)*(n-1)*6);
 let k=0;
 for(let y=0;y<n;y++)for(let x=0;x<n;x++){
  let i=y*n+x;
  vert[3*i]=r*(2*x/(n-1)-1);vert[3*i+1]=r*(2*y/(n-1)-1);
  vert[3*i+2]=side?z[i]:vert[3*i+1]*(grade||0);
  if(y+1<n&&x+1<n){
   idx[k++]=i;idx[k++]=i+1;idx[k++]=i+n+1;idx[k++]=i;idx[k++]=i+n+1;idx[k++]=i+n;
  }
 }
 const result=[makeBatch(gl,vert,idx,[-1,0,0],17)];
 for(const {pos,size} of blocks){
  const p=new Float32Array(8*3);
  for(let i=0;i<8;i++)for(let a=0;a<3;a++)p[i*3+a]=pos[a]+((i>>a)&1?1:-1)*size[a];
  const faces=new Uint32Array([0,1,3,0,3,2,4,5,7,4,7,6,0,1,5,0,5,4,2,3,7,2,7,6,0,2,6,0,6,4,1,3,7,1,7,5]);
  result.push(makeBatch(gl,p,faces,[2,size[2]>.03?1:0,0],18));
 }
 return result;
}

// The optional test rig uses the same 8 mm capsules as the collision model.
// Each ring is perpendicular to the tube, including the hemispherical end caps.
function rollBatches(gl){
 const xyz=[],idx=[],n=16;
 for(const [x,y,z,X,Y,Z] of hoops){
  const dy=Y-y,dz=Z-z,len=Math.hypot(dy,dz),uy=dy/len,uz=dz/len;
  const start=xyz.length/3;
  for(let i=0;i<10;i++){
   const a=(i<5?i-4:i-5)*Math.PI/8,r=.004*Math.cos(a),t=(i<5?0:len)+.004*Math.sin(a);
   for(let j=0;j<n;j++){
    const b=j*2*Math.PI/n,w=r*Math.sin(b);
    xyz.push(x+r*Math.cos(b),y+t*uy-w*uz,z+t*uz+w*uy);
    if(i){
     const k=start+(i-1)*n+j,l=start+(i-1)*n+(j+1)%n;
     idx.push(k,l,l+n,k,l+n,k+n);
    }
   }
  }
 }
 return makeBatch(gl,new Float32Array(xyz),new Uint32Array(idx),[1,.39,.09],0);
}

export async function initRenderer(canvas,bytes){
 const gl=canvas.getContext('webgl2',{alpha:false,antialias:true,depth:true,powerPreference:'high-performance'});
 if(!gl)throw new Error('Switchback needs WebGL 2. Enable graphics acceleration and reopen the page.');
 await MeshoptDecoder.ready;
 const shadowSize=2048,light=unit([.46,-.6,1]);
 let main,depth,fbo,texture,batches,bars,terrainKey=null,ground=[],lost=false;
 const id=ident(),tmp=new Float32Array(16);
 function upload(loc,m,off=0) {
  for(let i=0;i<4;++i)for(let j=0;j<4;++j)tmp[4*j+i]=m[off+4*i+j];
  gl.uniformMatrix4fv(loc,false,tmp);
 }
 function prepare(){
  main=program(gl,FS);depth=program(gl,DEPTH_FS);
  texture=gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D,texture);
  gl.texStorage2D(gl.TEXTURE_2D,1,gl.DEPTH_COMPONENT24,shadowSize,shadowSize);
  gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_COMPARE_MODE,gl.COMPARE_REF_TO_TEXTURE);
  gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_COMPARE_FUNC,gl.LEQUAL);
  gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MIN_FILTER,gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MAG_FILTER,gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_S,gl.CLAMP_TO_EDGE);
  gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_T,gl.CLAMP_TO_EDGE);
  fbo=gl.createFramebuffer();
  gl.bindFramebuffer(gl.FRAMEBUFFER,fbo);
  gl.framebufferTexture2D(gl.FRAMEBUFFER,gl.DEPTH_ATTACHMENT,gl.TEXTURE_2D,texture,0);
  gl.drawBuffers([gl.NONE]);gl.readBuffer(gl.NONE);
  if(gl.checkFramebufferStatus(gl.FRAMEBUFFER)!==gl.FRAMEBUFFER_COMPLETE)
   throw new Error('Unable to allocate shadow depth map.');
  gl.bindFramebuffer(gl.FRAMEBUFFER,null);
  gl.enable(gl.DEPTH_TEST);
  gl.clearColor(.105,.127,.154,1);
  batches=robotBatches(gl,bytes);bars=rollBatches(gl);ground=[];terrainKey=null;
 }
 prepare();
 canvas.addEventListener('webglcontextlost',e=>{e.preventDefault();lost=true});
 canvas.addEventListener('webglcontextrestored',()=>{prepare();lost=false});
 function draw(matrices,cam,point,terrain){
  if(lost||!gl.drawingBufferWidth||!gl.drawingBufferHeight)return;
  if(terrainKey!==terrain){
   for(const b of ground)b.dispose();
   ground=groundBatches(gl,terrain);terrainKey=terrain;
  }
  const w=gl.drawingBufferWidth,h=gl.drawingBufferHeight;
  const a=cam[0]*Math.PI/180,b=cam[1]*Math.PI/180;
  const eye=[Math.sin(a)*Math.cos(b),-Math.cos(a)*Math.cos(b),Math.sin(b)].map((x,i)=>point[i]+x*cam[2]);
  const vp=multiply([3.99*h/w,0,0,0,0,3.99,-.058,0,0,0,-1.02,-.202,0,0,-1,0],view(eye,point));
  const L=multiply([2.35,0,0,0,0,2.35,0,0,0,0,-.8,-.8,0,0,0,1],view(light.map((x,i)=>x+point[i]),point));
  const floor=ident();floor[3]=point[0];floor[7]=point[1];floor[11]=point[1]*(terrain.grade||0);
  function pass(p,shadow){
   gl.bindFramebuffer(gl.FRAMEBUFFER,shadow?fbo:null);
   gl.viewport(0,0,shadow?shadowSize:w,shadow?shadowSize:h);
   gl.clear(shadow?gl.DEPTH_BUFFER_BIT:gl.DEPTH_BUFFER_BIT|gl.COLOR_BUFFER_BIT);
   gl.useProgram(p.program);
   upload(p.vp,shadow?L:vp);
   if(!shadow){
    upload(p.L,L);
    gl.uniform3fv(p.light,light);gl.uniform3fv(p.eye,eye);
    gl.uniform2f(p.size,w,h);gl.uniform1f(p.scene,terrain.scene);gl.uniform3fv(p.toes,bodyToes(matrices));
    gl.activeTexture(gl.TEXTURE0);gl.bindTexture(gl.TEXTURE_2D,texture);gl.uniform1i(p.sm,0);
   }
   let last=-1;
   function paint(g){
    if(g.id!==last){
     if(g.id<17)upload(p.M,matrices,g.id*16);
     else upload(p.M,g.id===17&&!terrain.side?floor:id);
     last=g.id;
    }
    if(!shadow)gl.uniform3fv(p.C,g.color);
    gl.bindVertexArray(g.vao);
    gl.drawElements(gl.TRIANGLES,g.count,gl.UNSIGNED_INT,0);
   }
   for(const g of batches)paint(g);
   if(terrain.rig)paint(bars);
   for(let i=shadow?1:0;i<ground.length;i++)paint(ground[i]);
  }
  pass(depth,true);pass(main,false);
  gl.bindVertexArray(null);
 }
 return {draw};
}
