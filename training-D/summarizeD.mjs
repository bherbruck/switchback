import fs from 'node:fs'
import {fileURLToPath} from 'node:url'
import {dirname} from 'node:path'
const dir=dirname(fileURLToPath(import.meta.url)), get=name=>JSON.parse(fs.readFileSync(dir+'/'+name+'.json'))
const mean=(rows,f)=>rows.reduce((s,row)=>s+f(row),0)/rows.length
const fmt=x=>Math.round(x*1e4)/1e4
const fields=['tilt','peak','rot','lin','ang','effort']
const agg=a=>({
 n:a.length,ms:a.reduce((s,t)=>s+t.ms,0),failed:a.filter(r=>r.failed).length,
 ...Object.fromEntries(fields.map(k=>[k,fmt(mean(a,row=>row[k]))])),
 clips:a.reduce((s,t)=>s+t.clips,0)
})
const classify=rows=>({
 flat:agg(rows.filter(x=>x.scene===2&&!x.label.startsWith('demo'))),
 terrain:agg(rows.filter(x=>x.scene!==2&&!x.label.startsWith('demo'))),
 combined:agg(rows.filter(x=>!x.label.startsWith('demo'))),
 ...(rows.some(x=>x.label.startsWith('demo'))?{demos:agg(rows.filter(x=>x.label.startsWith('demo')))}:{})
})
const metrics={training:{before:classify(get('baseline-train')),after:classify(get('tuned-train'))},
 test:{before:classify(get('before')),after:classify(get('after'))}}
for(const name of ['before','after']){
 const r=get(name)
 const seg=(key,i)=>r.find(x=>x.label===key).segments[i]
 const left=seg('curveL',1),right=seg('curveR',1)
 metrics.test[name].tracked={
 cruise:fmt(seg('fast',1).forward),
 arcSpeed:fmt(.5*(left.forward+right.forward)),
 arcTurn:fmt(.5*(left.turn-right.turn)),
 pivot:fmt(.5*(seg('pivotL',1).turn-seg('pivotR',1).turn)),
 afterRelease:fmt(.5*(seg('curveL',2).net-seg('curveR',2).net))
 }
}
console.log(JSON.stringify(metrics,null,2))
fs.writeFileSync(dir+'/metrics.json',JSON.stringify(metrics,null,2))
