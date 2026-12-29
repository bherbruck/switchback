// Run the same input timings as the desktop steering tests, using the bundled browser physics.
import {Simulation} from './simulation.mjs';
import load from '@mujoco/mujoco';
import fs from 'node:fs';
const mj=await load(),s=new Simulation(mj);
const table=fs.readFileSync('reference.csv','utf8').trim().split(/\r?\n/);
const columns=table.shift().split(',');
const results=[];
function number(n){return Math.round(n*1000)/1000}
function cmd(keys,f){return [keys.includes('W')?f:0,0,keys.includes('Q')?f:keys.includes('E')?-f:0,0]}
for(let line of table){
  const r=Object.fromEntries(line.split(',').map((v,i)=>[columns[i],v]));
  const factor=r.case.startsWith('fine')?.22:1;
  const dir=r.turn.includes('Q')?1:-1,start=+r.press_ms,end=start+(+r.hold_ms);
  s.reset(2);
  let yaw=0,prev=0,zero=0,peak=0,on=null,before=0,atEnd=0,forward=0;
  for(let k=0;k<=end+2000;k+=10){
    const state=s.state();
    yaw+=dir*((state.heading-prev+540)%360-180);prev=state.heading;
    if(k===start)zero=yaw;
    if(k>=start){
      peak=Math.min(peak,yaw-zero);
      if(on==null&&yaw-zero-(r.case.startsWith('reverse')?peak:0)>=1)on=k-start;
    }
    if(k===end-1400)before=yaw;
    if(k===end)atEnd=yaw;
    if(k>=end-1400&&k<end){
      const v=s.views.qvel,h=prev*Math.PI/180;
      forward+=1000*(v[0]*Math.cos(h)+v[1]*Math.sin(h))/140;
    }
    s.manual(cmd(k<start?r.prior:k<end?r.turn:r.turn.includes('W')?'W':'',factor));
    s.tick(10);
  }
  const row={case:r.case,turn:r.turn,press_ms:start,hold_ms:+r.hold_ms,one_deg_ms:on,turn_rate_dps:r.turn_rate_dps?number((atEnd-before)/1.4):null,
     fwd_mm_s:r.fwd_mm_s?number(forward):null,release_deg:number(yaw-atEnd),net_deg:number(yaw-zero),tilt_peak_deg:number(360/Math.PI*Math.asin(s.peakTilt)),clipped_ms:s.clipped};
  results.push(row);console.log(Object.values(row).join(' '));
}
let demos=[];
for(let i=0;i<6;i++){
  s.reset(i);s.action('demo');
  let start=performance.now();
  while(s.demo&&!s.edge)s.tick(10);
  const {heading,tilt,clip,t}=s.state();
  const row={scene:i,t,heading:number(heading),tilt:number(tilt),peakTilt:number(360/Math.PI*Math.asin(s.peakTilt)),x:number(s.views.qpos[0]),y:number(s.views.qpos[1]),clip,edge:s.edge};
  console.log('demo',JSON.stringify(row),Math.round(performance.now()-start)+'ms');demos.push(row);
}
s.dispose();
fs.writeFileSync('results.json',JSON.stringify({mujoco:mj.mj_versionString(),results,demos},null,2));
