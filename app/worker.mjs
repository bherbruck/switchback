import load from '@mujoco/mujoco';
import {Simulation} from './simulation.mjs';
import {gunzipSync} from 'fflate';

let sim,rate=1,carry=0,lastScene=null,previous=0;
function frame(now,events){
  let elapsed=previous?Math.max(0,Math.min(80,now-previous)):0;
  previous=now;
  for(const e of events){
    if(e[0]==='rate')rate=e[1];
    else if(e[0]==='hidden'){previous=0;elapsed=0}
    else sim.action(...e);
  }
  if(lastScene!==sim.terrain){carry=0;elapsed=0}
  carry+=rate*elapsed;
  const count=Math.floor(carry);
  carry-=count;
  // Keep cancel and pause responsive while the worker evaluates candidate rolls.
  // Let playback slow down on busy devices. Physics still advances in 1 ms steps.
  const preview=sim.hind?.search&&!sim.hind.searchDone;
  sim.tick(preview?Math.min(count,12):sim.recovery?.search?Math.min(count,16):count);
  const matrices=sim.matrices(),data={state:sim.state(),matrices,point:sim.center,rate,idle:sim.idle&&sim.steps>sim.pushUntil+750};
  if(lastScene!==sim.terrain)data.terrain=lastScene=sim.terrain;
  self.postMessage(data,[matrices.buffer]);
}
self.onmessage=async({data})=>{
  try{
    if(data.wasm){
      const mj=await load({wasmBinary:gunzipSync(data.wasm),locateFile:file=>file});
      sim=new Simulation(mj,2,427,{motorSeed:data.standard?0:427});
      self.postMessage({version:mj.mj_versionString()});
    }else frame(data.now,data.events);
  }catch(e){self.postMessage({error:String(e?.stack||e)})}
};
