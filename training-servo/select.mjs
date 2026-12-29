import fs from 'node:fs'
const read=name=>JSON.parse(fs.readFileSync(new URL(name+'.json',import.meta.url)))
const flat=read('flat-g9'),terrain=read('terrain-g8')
const final={...flat,policy:terrain.policy,shaping:[flat.shaping[0],terrain.shaping[1]]}
fs.writeFileSync(new URL('final.json',import.meta.url),JSON.stringify(final))
console.log('Matches shipped weights',JSON.stringify(final)===JSON.stringify(read('nets')))
