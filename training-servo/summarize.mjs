import fs from 'node:fs'
import assert from 'node:assert/strict'
const dir=process.argv[2]||'evidence',newName=process.argv[3]||'final'
const read=file=>JSON.parse(fs.readFileSync(dir+'/'+file+'.json','utf8'))
const sum=a=>a.reduce((s,x)=>s+x,0)
function summarize(name,passes){
 const rows=passes.flatMap(k=>read(name+'-pass'+k))
 assert.equal(rows.length,24*passes.length)
 const failed=rows.filter(x=>x.failed)
 if(failed.length)throw Error('Failures: '+failed.map(x=>x.label))
 const mean=a=>+(sum(a)/a.length).toFixed(4)
 const measurement=(label,i,key)=>mean(rows.filter(x=>x.label===label).map(x=>x.segments[i][key]))
 return {name,runs:rows.length,
  forward:measurement('sprint',1,'forward'),turnL:measurement('movingL',1,'turn'),turnR:measurement('movingR',1,'turn'),
  left:measurement('strafe',0,'lateral'),right:measurement('strafe',1,'lateral'),
  ...Object.fromEntries(['rot','tilt','peak','lin','ang'].map(k=>[k,mean(rows.map(x=>x[k]))])),
  ...(passes[0]?{limitedPercent:+(100*sum(rows.map(x=>x.clips))/sum(rows.map(x=>x.ms))).toFixed(2),
   rmsMax:Math.max(...rows.map(x=>x.peakRms)),peakTorque:Math.max(...rows.map(x=>x.motor.peak))}:{})}
}
for(const passes of [[0],[1,2,3]]) console.table(['previous',newName].map(name=>summarize(name,passes)))
