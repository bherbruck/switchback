// Build a lightweight 3MF viewing model at the simulated four-foot stance.
import {MeshoptDecoder} from 'meshoptimizer/decoder'
import {unzlibSync,zipSync,strToU8} from 'fflate'
import load from '@mujoco/mujoco'
import {Simulation} from './simulation.mjs'
import fs from 'node:fs'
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
    xyz[3*i+2]=packed[4*i+2]*.000005-(b>0 && b%4===0?.002:0); // Undo unsigned foot encoding offset.
   }
   const color=[(c&255)/255,((c>>8)&255)/255,((c>>16)&255)/255];
   result.push({xyz,index,color,b});
  }
 }
 if(pos!==src.byteLength)throw new Error("Invalid CAD mesh length");
 return result;
}

const s=new Simulation(await load());s.tick(1200)
const matrix=s.matrices()
await MeshoptDecoder.ready
const groups=robotBatches(null,fs.readFileSync('robot.bin'))
let mat='',objects='',build=''
for(let [i,{xyz,index,color,b}] of groups.entries()){
 const col=color.map(x=>Math.round(x*255).toString(16).padStart(2,'0')).join('').toUpperCase()
 mat+='<base name="Finish '+i+'" displaycolor="#'+col+'"/>'
 let v=[],t=[]
 for(let j=0;j<xyz.length;j+=3){
  const p=[0,1,2].map(k=>{const q=b*16+k*4;return ((matrix[q]*xyz[j]+matrix[q+1]*xyz[j+1]+matrix[q+2]*xyz[j+2]+matrix[q+3])*1000).toFixed(4)})
  v.push('<vertex x="'+p[0]+'" y="'+p[1]+'" z="'+p[2]+'"/>')
 }
 for(let j=0;j<index.length;j+=3)t.push('<triangle v1="'+index[j]+'" v2="'+index[j+1]+'" v3="'+index[j+2]+'"/>')
 objects+='<object id="'+(i+2)+'" type="model" pid="1" pindex="'+i+'"><mesh><vertices>'+v.join('')+'</vertices><triangles>'+t.join('')+'</triangles></mesh></object>'
 build+='<item objectid="'+(i+2)+'"/>'
}
const model='<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><metadata name="Title">Switchback display model</metadata><resources><basematerials id="1">'+mat+'</basematerials>'+objects+'</resources><build>'+build+'</build></model>'
fs.writeFileSync('../hardware/Preview.3mf',zipSync({
 '[Content_Types].xml':strToU8('<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>'),
 '_rels/.rels':strToU8('<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>'),
 '3D/3dmodel.model':strToU8(model)
},{level:6}))
s.dispose()
