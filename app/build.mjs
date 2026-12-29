import {build} from 'esbuild';
import fs from 'node:fs';
import {gzipSync} from 'node:zlib';
const read=p=>fs.readFileSync(p,'utf8').replace(/^\uFEFF/,'');
const b64=p=>fs.readFileSync(p).toString('base64');
const pack=async(file,format)=>(await build({entryPoints:[file],write:false,bundle:true,target:'es2022',format,define:{'import.meta.url':'self.location.href'},external:['module'],minify:true,legalComments:'inline',charset:'utf8'})).outputFiles[0];
const logic=await pack('worker.mjs','iife'),front=await pack('site/app.js','iife');
const scripts={logic:Buffer.from(logic.contents).toString('base64'),engine:gzipSync(fs.readFileSync('node_modules/@mujoco/mujoco/mujoco.wasm'),{level:9}).toString('base64'),robot:b64('robot.bin')};
const assets=Object.entries(scripts).map(([key,data])=>'<script type="application/octet-stream" id="'+key+'">'+data+'</script>').join('\n');
const txt=['Switchback 1.1 Â· SolidCraft Drive\nMuJoCo WASM 4.2.0 by Google DeepMind, distributed under Apache 2.0. JS glue bundled and minified.','The included licenses cover the engine and third-party dependencies.'];
for(let f of fs.readdirSync('licenses'))txt.push(f+'\n\n'+read('licenses/'+f));
const credits='data:text/plain;charset=utf-8;base64,'+Buffer.from(txt.join('\n\n')).toString('base64');
const styles=read('site/style.css').replace(/url\((inter|mono).woff2\)/g,(_,f)=>"url(data:font/woff2;base64,"+b64('site/'+f+'.woff2')+')');
const icons=read('site/icons.svg').replaceAll('<symbol id="','<symbol id="icon-').replace('<svg ','<svg style="display:none" ');
let html=read('site/index.html').replace(/\/?mark.png/g,'data:image/png;base64,'+b64('site/mark.png'))
 .replace(/<link rel="stylesheet".*?<\/script>/,()=>'<style>'+styles+'</style>')
 .replace('<body>',()=>'<body>'+icons)
 .replace('id="credits"',()=> 'id="credits" href="'+credits+'"')
 .replace('</body>',()=>assets+'<script>'+front.text.replace(/<\/script/gi,'<\\/script')+'</script></body>');
// The portable build has no linked video, images, CAD downloads or external pages.
if(process.argv.includes('--standalone')){
 const a=html.indexOf('<article id="notebook">'),b=html.indexOf('<dialog id="shortcuts">');
 if(a<0||b<=a)throw Error('Notebook boundary missing');
 html=(html.slice(0,a)+html.slice(b))
  .replace(/<nav class="links">.*?<\/nav>/,'')
  .replace(/<link rel="canonical".*?>/,'')
  .replace(/<meta (?:property="og:|name="twitter:).*?>/g,'');
}
const out=process.argv[2]||'Switchback.html';
fs.writeFileSync(out,html);
console.log(out,fs.statSync(out).size,'bytes');

