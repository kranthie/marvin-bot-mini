// Run after the site build. Keep the guide, CAD data and WebGL fallback
// drawings in one double-clickable file. Reference links go to Pages.
import fs from 'node:fs';
import { rolldown } from 'rolldown';

const root = new URL('../',import.meta.url);
const page = new URL('dist/build/guide/index.html',root);
const out = new URL('../outputs/Marvin-Mini-3D-assembly.html',root);
const read = path => fs.readFileSync(new URL(path,root),'utf8');
const dataURI = (path,mime) => 'data:' + mime + ';base64,' + fs.readFileSync(new URL(path,root)).toString('base64');
const drawings = {};
for (const name of ['fit-kit','knee-fit','torso-fit','assembly_steps']) {
  drawings[name] = dataURI('dist/repo-media/docs/media/'+name+'.png.preview.webp','image/webp');
}
const bundle = await rolldown({input:'src/assembly/guide.js'});
const {output} = await bundle.generate({format:'iife', minify:true, comments:{legal:true}});
await bundle.close();
if (output.length !== 1) throw Error('Expected a single viewer bundle');
const code = [
  '/*' + read('node_modules/three/LICENSE') + '*/',
  read('dist/guide/model/assembly.js'),
  'window.MARVIN_DRAWINGS=' + JSON.stringify(drawings) + ';',
  output[0].code,
].join('\n').replace(/<\/script/gi,'<\\/script');
const html = read(page);
const canonical = html.match(/<link rel="canonical" href="([^"]+)"/)[1];
const file = html.replace('<html ', '<html data-offline ')
  .replace(/<script [^>]*src="[^"]+"><\/script>/g,'')
  .replace(/<link rel="stylesheet"[^>]*>/g,'')
  .replace('</head>',()=>'<style>'+read('src/assembly/guide.css')+read('src/assembly/scene.css')+'</style></head>')
  .replaceAll('/marvin-bot-mini/favicon.svg',dataURI('dist/favicon.svg','image/svg+xml'))
  .replace(/href="\/marvin-bot-mini\/(guide\/plates\/[a-z0-9_.-]+)"/g, (_,path)=>
    'href="'+dataURI('dist/'+path,path.endsWith('.3mf')?'model/3mf':'application/json')+'"')
  .replace(/href="(\.\.\/[^"]*|\/marvin-bot-mini\/[^"]*)"/g, (_,href)=>'href="'+new URL(href,canonical)+'"')
  .replace('</body>',()=>'<script>'+code+'</script></body>');
if (!file.includes('id="steps"') || !file.includes('<style>') || /<script [^>]*src=/.test(file) ||
    (file.match(/href="data:model\/3mf;base64,/g) ?? []).length!==3 ||
    !file.includes('href="data:application/json;base64,')) {
  throw Error('Unexpected assembly page template');
}
fs.mkdirSync(new URL('.',out),{recursive:true});
fs.writeFileSync(out,file);
console.log('Wrote ' + out.pathname);
