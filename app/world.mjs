// The six original MJCFs include the exact initial height fields.
// New seeds use the same multiscale Gaussian surface and smooth centre patch.
import {splitXML} from './motors.mjs'
import hoops from './hoops.json' with {type:'json'};
import worlds from './worlds.json' with {type:'json'};
export const clip=(x,a,b)=>Math.min(b,Math.max(a,x));
function newHills(seed,xml){
  let r=seed||1;
  function rand(){r^=r<<13;r^=r>>>17;r^=r<<5;return ((r>>>0)+.5)/4294967296}
  const n=121, size=n*n, z=new Float64Array(size), tmp=new Float64Array(size);
  const reflect=i=>i<0?-1-i:i>=n?2*n-1-i:i;
  for(const [sigma,amp] of [[5,.005],[2,.003],[1,.0017],[.55,.00065]]){
    const a=Float64Array.from(z,()=>Math.sqrt(-2*Math.log(rand()))*Math.cos(2*Math.PI*rand()));
    const radius=Math.round(4*sigma);
    const kernel=Array.from({length:2*radius+1},(_,i)=>Math.exp(-.5*((i-radius)/sigma)**2));
    let sum=0,sq=0;
    for(let i=0;i<size;i++){
      let t=0;
      for(let j=-radius;j<=radius;j++)t+=a[i-i%n+reflect(i%n+j)]*kernel[j+radius];
      tmp[i]=t;
    }
    for(let i=0;i<size;i++){
      let t=0;
      for(let j=-radius;j<=radius;j++)t+=tmp[i%n+n*reflect(Math.floor(i/n)+j)]*kernel[j+radius];
      a[i]=t;sum+=t;sq+=t*t;
    }
    const s=amp/Math.sqrt(sq/size-(sum/size)**2);
    for(let i=0;i<size;i++)z[i]+=a[i]*s;
  }
  for(let i=0;i<size;i++)z[i]=.016*Math.tanh(z[i]/.016)*clip((Math.hypot(i%n-60,Math.floor(i/n)-60)/30-.20)/.18,0,1);
  const min=Math.min(...z),height=Math.max(...z)-min;
  return xml.replace(/<hfield [^>]+>/,'<hfield name="trail" nrow="121" ncol="121" size="2 2 '+height+' .03" elevation="'+Array.from(z,x=>x.toFixed(6)).join(' ')+'"/>')
    .replace(/name="ground" type="hfield" pos="[^"]+"/,'name="ground" type="hfield" pos="0 0 '+min+'"');
}
// Two independent lanes. All heights, widths and gaps are in metres.
export function randomRails(seed){
  let r=seed>>>0
  function unit(){r=(Math.imul(1664525,r)+1013904223)>>>0;return r/4294967296}
  const blocks=[]
  for(const sign of [1,-1]){
    let x=.26+.085*unit()
    for(let i=0;i<6;i++){
      const h=.004+.004*unit(),width=.006+.008*unit()
      blocks.push({pos:[x,sign*.14,h/2],size:[width/2,.11,h/2]})
      x+=.105+.085*unit()
    }
  }
  return blocks
}
export function course(scene,seed){
  const def=worlds[scene]
  let xml=scene===3&&seed!==427?newHills(seed,def.xml):def.xml,blocks=def.blocks
  if(scene===4&&seed!==427){
    blocks=randomRails(seed)
    const boxes=blocks.map(({pos,size},i)=>'<geom name="obstacle'+i+'" type="box" size="'+size.join(' ')+'" pos="'+pos.join(' ')+'" friction="0.9 .003 .0001" />').join('')
    xml=xml.replace(/<geom name="obstacle\d+"[^>]+>/g,'').replace('</worldbody>',boxes+'</worldbody>')
  }
  return {xml,blocks}
}
export function world(mj,scene,seed,rig=false,variation=null,sub=4){
  const def=worlds[scene];
  let {xml,blocks}=course(scene,seed);
  if(rig){
    const tubes=hoops.map(line=>'<geom type="capsule" fromto="'+line.join(' ')+'" size=".004" density="1150"/>').join('');
    xml=xml.replace('<geom name="hull"','<body name="RollHoops">'+tubes+'</body><geom name="hull"');
  }
  const nominal=mj.MjModel.from_xml_string(xml)
  const M=variation?mj.MjModel.from_xml_string(splitXML(xml,variation,sub)):nominal
  const d=new mj.MjData(M),extra=variation?12:0
  // A fixed foot still has a CAD mesh and a collision body but no passive joint.
  // 7 floating base coordinates + 12 motor angles, no ankle state.
  if(M.nq!==19+extra||M.nv!==18+extra||M.nu!==12||M.nbody!==(rig?19:18)+extra){
    d.delete();M.delete();if(nominal!==M)nominal.delete();
    throw Error("Unexpected Switchback fixed-foot model layout.");
  }
  const side=M.nhfield?M.hfield_nrow[0]:0, grade=scene===1?-Math.tan(Math.PI/15):0;
  const z=side?Float32Array.from(M.hfield_data,(v)=>v*M.hfield_size[2]+M.geom_pos[2]):new Float32Array();
  const terrain={scene,seed,rig,side,grade,z,blocks};
  // Bind pose of the CAD assembly, before applying the simulated joint angles.
  d.qpos.set([0,0,0,1,0,0,0]);
  mj.mj_kinematics(M,d);
  const R=d.xmat.slice(), P=d.xpos.slice();
  function matrices(){
    const out=new Float32Array(17*16),r=d.xmat,p=d.xpos;
    for(let i=1;i<=17;i++){
      let t=(i-1)*16;
      for(let j=0;j<3;j++){
        const a=9*i+j*3;
        for(let k=0;k<3;k++){
          const b=9*i+k*3;
          out[t+k]=r[a]*R[b]+r[a+1]*R[b+1]+r[a+2]*R[b+2];
        }
        out[t+3]=p[3*i+j]-out[t]*P[3*i]-out[t+1]*P[3*i+1]-out[t+2]*P[3*i+2];t+=4;
      }
      out[t+3]=1;
    }
    return out;
  }
  let end=0;
  const route=def.route.map(([seconds,...cmd])=>({until:end+=Math.round(seconds*1000),cmd}));
  return {M,nominal,d,terrain,matrices,end,route};
}
