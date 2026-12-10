// Execute our generated report code against lightweight DOM/canvas stubs.
// This checks initialization and event handlers; it is not a visual browser test.
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');
const assert = require('node:assert/strict');
const html = fs.readFileSync(path.join(__dirname,'../outputs/index.html'),'utf8');
const scripts = [...html.matchAll(/<script>([\s\S]*?)<\/script>/g)];
assert.equal(scripts.length,1);
assert(!html.includes('__EXPERIMENT_DATA__'));
let drawCalls=0,frame;
const canvasContext = new Proxy({}, {get:()=>()=>{drawCalls++;}, set:()=>true});
class Element {
  constructor(){this.children=[];this.style={};this.value='';this.textContent='';this.checked=false;}
  append(...items){this.children.push(...items);}
  appendChild(item){this.append(item);}
  replaceChildren(...items){this.children=items;}
  getContext(){return canvasContext;}
}
const elements=Object.fromEntries([...html.matchAll(/\bid="([^"]+)"/g)].map(m=>[m[1],new Element()]));
elements.variant.value='combined';elements.speed.value='2';elements.trails.checked=true;
const context=vm.createContext({document:{getElementById:id=>{
  assert(elements[id],'Missing element '+id);return elements[id];
},createElement:()=>new Element()},performance:{now:()=>0},requestAnimationFrame:callback=>{frame=callback;}});
new vm.Script(scripts[0][1],{filename:'generated-report.js'}).runInContext(context,{timeout:5000});
assert.equal(elements.scenario.children.length,30);
assert.equal(elements.cards.children.length,4);
assert.equal(elements.metrics.children.length,4);
assert(drawCalls>0);
elements.play.onclick();assert.equal(elements.play.textContent,'暂停');
frame(1000);assert.match(elements.step.textContent,/t = 1 \/ /);
elements.time.value='3';elements.time.oninput();assert.match(elements.step.textContent,/t = 3 \/ /);
elements.reset.onclick();assert.match(elements.step.textContent,/t = 0 \/ /);
for(let scenario=0;scenario<30;scenario++){
  elements.scenario.value=String(scenario);elements.scenario.onchange();
  for(const variant of ['baseline','bfs_only','hash_only','combined']){
    elements.variant.value=variant;elements.variant.onchange();
    assert.equal(elements.metrics.children.length,4);
    assert.match(elements.step.textContent,/t = 0 \/ /);
  }
}
elements.trails.checked=false;elements.trails.onchange();
console.log('Passed: report initialization, playback/reset/slider, 30 scenes × 4 configurations (DOM stubs; no visual inspection)');
