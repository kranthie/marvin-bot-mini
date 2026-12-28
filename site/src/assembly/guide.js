import { createStudio } from './scene.js';
import { createLog } from './log.js';
import { makePlan, passed, prerequisite, actionGroups, resumeTarget } from './plan.js';
import { createPanels } from './panels.js';

const $ = id=>document.getElementById(id);
const plan = makePlan(JSON.parse($('steps').textContent));
const steps = plan.flatMap(p=>p.steps);
const log = createLog(steps);
const entry = s=>log.state.entries[s.id];
const complete = s=>passed(entry(s));
const byId = id=>steps.find(s=>s.id===id);
const phaseOf = id=>plan.find(p=>p.id===id);
const owners = s=>phaseOf(s.phase).steps;
const missed = s=>prerequisite(steps,s,log.state.entries);
const progress = list=>list.filter(complete).length + ' of ' + list.length;
let phase, step, index=0, showModel, reading=false;
const current = ()=>step.actions[index];
const panels = createPanels({log,steps,plan,entry,complete,phaseOf,openStep,overview,renderProgress});
function card(label,detail,onclick,state='',number='') {
  const button=document.createElement('button');
  button.className='card '+state;
  const mark=document.createElement('span');
  mark.className='number';
  mark.textContent=state==='done'?'✓':state==='blocked'?'!':number;
  const body=document.createElement('span');
  body.textContent=label;
  const sub=document.createElement('small');
  sub.textContent=detail;
  body.append(sub);
  const arrow=document.createElement('span');
  arrow.textContent='›';
  button.append(mark,body,arrow);
  button.onclick=onclick;
  return button;
}
function cards() {
  const list=phase?.steps ?? steps;
  const target=resumeTarget(steps,list,log.state);
  const hold=phase && target.phase!==phase.id ? target : null;
  const review=list.every(complete);
  const nextPhase=review && phase && plan.slice(plan.indexOf(phase)+1).find(p=>p.steps.some(s=>!complete(s)));
  const last=byId(log.state.last);
  $('road-title').textContent=review ? progress(list)+' steps checked' : phase ? 'Choose a step' : 'Choose a phase';
  $('road-description').textContent=review ? 'Your observations are in the fit log. Export a copy to keep with this set of parts.' : phase ? phase.goal :
    'Start with the left knee. Test the torso separately, then explore the standard frame in 3D.';
  $('road-status').textContent=hold ? 'Preview only. Finish the knee trial before starting the torso.' :
    review || phase?.id==='frame' ? 'Keep full-frame printing and power on hold.' :
    'Use the split fit kit. Keep all trial parts unplugged, supported and unloaded.';
  const label=phaseOf(target.phase).title+' · Step '+target.number+(entry(target).action?' · Action '+(entry(target).action+1):'');
  $('start').textContent=nextPhase?'Continue to '+nextPhase.title+' · '+nextPhase.kind+' →':
    review?'Open fit log →':entry(target).blocked?'Revisit '+label+' →':
    target===last?'Resume '+label+' →':target===steps[0]?'Start Plate 1 →':
    target.phase==='frame'?'Review '+label+' →':'Continue to '+label+' →';
  $('start').onclick=()=>nextPhase?overview(nextPhase):review?panels.log():openStep(target,entry(target).action,true);
  const items=$('cards');
  items.replaceChildren();
  if (!phase) {
    for (const p of plan) {
      const state=p.steps.some(s=>entry(s).blocked)?'blocked':p.steps.every(complete)?'done':'';
      const detail=p.id==='knee'?'Thigh, shin and removal':p.id==='torso'?'Shoulders, neck and access':'Pelvis to head · review only';
      items.append(card(p.title+' · '+p.kind,detail+' · '+progress(p.steps),()=>overview(p),state,'0'+(plan.indexOf(p)+1)));
    }
    return;
  }
  for(const group of phase.groups) {
    const box=document.createElement('details');
    box.open=group.index===(hold?0:target.group);
    const heading=document.createElement('summary');
    heading.textContent=group.title+'  ·  '+progress(group.steps);
    const tray=document.createElement('p');
    tray.textContent=group.kit;
    box.append(heading,tray);
    const plate=panels.supplies.groupLink(phase.id,group.index);
    if(plate)box.append(plate);
    for (const s of group.steps) {
      const state=entry(s).blocked?'blocked':complete(s)?'done':'';
      const detail=state==='blocked'?'Blocked · '+entry(s).blocked:
        s.actions.length+' action'+(s.actions.length===1?'':'s')+(entry(s).note?' · Note':'');
      box.append(card(s.title,detail,()=>openStep(s),state,s.number));
    }
    items.append(box);
  }
}

function storeLocation(hash,push) {
  if (location.hash==='#'+hash) return;
  try { history[push?'pushState':'replaceState'](null,'','#'+hash); }
  catch { /* A file opened locally may disallow History API writes. */ }
}
function top() {
  window.scrollTo(0,0);
  $('instructions').scrollTop=$('cards').scrollTop=0;
}
function mode(isStep) {
  $('work').hidden=$('jump-area').hidden=!isStep;
  $('roadmap').hidden=isStep;
  $('map').hidden=!phase;
  document.body.dataset.view=isStep?'step':phase?'phase':'overview';
  $('title').hidden=isStep;
  $('mode').textContent=phase?.id==='frame'?'Design review only':'Fit only · No power or load';
  $('map').textContent=isStep?'‹ '+phase.title:'‹ All phases';
  $('map').onclick=()=>overview(isStep?phase:null);
  $('context').textContent=isStep?phase.groups[step.group].title:phase?
    phase.kind+' · '+phase.steps.length+' steps':'Build plan · 3 phases';
}
function overview(p=null,push=true) {
  panels.close();
  stopVoice();
  phase=p; step=null; index=0;
  mode(false);
  $('title').textContent=p?.title ?? 'Build overview';
  $('action-title').textContent=p?.id==='knee'?'Plate 1 · What to set out':p?.id==='torso'?'Separate torso trial':'Marvin Bot Mini · Standard frame';
  $('instruction').textContent=p?.id==='knee'?'Set the shin and outer plate aside until the thigh passes the removal check.':
    p?.id==='torso'?'Inspect the open torso, four shoulder rails and six rear seats. Keep the computer, battery and covers off.':
    'The standard mounts trap 21 servo cases. Hold the full print run and powered assembly.';
  $('action-kit').textContent=p?.id==='knee'||p?.id==='torso'?p.groups[0].kit:'';
  $('wide-stop').textContent=$('mode').textContent;
  $('wide-prev').hidden=$('wide-next').hidden=true;
  renderProgress();
  const scene=p && p.id!=='frame' ? p.steps[0] : {...steps.at(-1),active:[],focus:null,eye:[1,.42,.1],routes:/./,still:true};
  model(scene);
  top();
  storeLocation(p?'plan-'+p.id:'overview',push);
}

function fallback(scene) {
  $('loading').hidden=true;
  for (const id of ['tools','motion','inspection','legend','scene','callouts']) $(id).hidden=true;
  $('fallback').hidden=false;
  const picture=scene.phase==='frame'?'assembly_steps':scene.phase==='torso'?'torso-fit':
    scene.id==='knee-overview'||scene.id==='knee-plate-1'?'fit-kit':'knee-fit';
  $('drawing').src=window.MARVIN_DRAWINGS?.[picture] ?? '../../repo-media/docs/media/'+picture+'.png.preview.webp';
}
function model(scene) {
  if (!showModel) return fallback(scene);
  showModel(scene);
}

function renderProgress() {
  panels.supplies.controls(phase,step);
  const blocked=steps.filter(s=>entry(s).blocked);
  $('log-label').textContent=blocked.length?'Fit log · '+blocked.length+' blocked':'Fit log';
  $('log-open').classList.toggle('attention',blocked.length>0);
  $('storage-alert').hidden=!log.warning;
  $('storage-alert').textContent=log.warning;
  $('status').textContent=progress(steps)+' steps checked · Saved in this browser';
  if (log.warning) $('status').textContent='Export your fit log to keep this session.';
  if (!step) return cards();
  for (const option of $('jump').options) {
    const s=byId(option.value);
    option.textContent=(entry(s).blocked?'! ':complete(s)?'✓ ':'')+s.number+'. '+s.title;
  }
  const data=entry(step), gate=missed(step);
  const frame=phase.id==='frame';
  $('held').hidden=!gate;
  if(gate) {
    $('held').textContent='Preview · Return to '+phaseOf(gate.phase).title+' step '+gate.number+(entry(gate).blocked?' (blocked)':'')+' →';
    $('held').onclick=()=>openStep(gate);
  }
  $('block').textContent=data.blocked?'Edit problem':'Report a problem';
  $('add-note').textContent=data.note?'View note':'Add note';
  $('issue').hidden=!data.blocked;
  $('issue').textContent=data.blocked?'Blocked at action '+(data.action+1)+' · '+data.blocked:'';
  $('checks-title').textContent=(frame?'Review checks':'Fit checks')+' · '+data.marks.filter(Boolean).length+'/'+data.marks.length;
  $('checks').replaceChildren(...step.checks.map((text,i)=>{
    const label=document.createElement('label');
    const box=document.createElement('input');
    box.type='checkbox';
    box.disabled=!!gate;
    box.checked=data.marks[i];
    box.onchange=()=>{
      const marks=[...entry(step).marks];
      marks[i]=box.checked;
      log.edit(step.id,{marks,action:entry(step).blocked?entry(step).action:index});
      renderProgress();
      $('checks').querySelectorAll('input')[i].focus({preventScroll:true});
    };
    label.append(box,text);
    return label;
  }));
  const checked=data.marks.every(Boolean);
  $('continue').disabled=!checked || !!gate;
  $('continue').textContent=gate?'Preview only':data.blocked?'Recheck passed':step===steps.at(-1)?'Finish review':
    step===phase.steps.at(-1)?'Phase summary →':checked?'Continue →':'Confirm checks';
  $('prev').disabled=$('wide-prev').disabled=step===steps[0] && index===0;
  $('back-step').disabled=step===steps[0];
  $('preview-next').textContent=step===steps.at(-1)?'View log':'Preview next →';
}

function openStep(s,at=entry(s).action,save=false,push=true) {
  panels.close();
  stopVoice();
  step=s;phase=phaseOf(s.phase);
  index=Math.min(Math.max(0,at),s.actions.length-1);
  if(save && !entry(s).blocked && !missed(s))log.resume(s.id,index);
  mode(true);
  $('jump').value=s.id;
  $('step-count').textContent='Step '+s.number+' / '+phase.steps.length;
  $('wide-prev').hidden=$('wide-next').hidden=false;
  $('action-title').textContent=current().title;
  $('instruction').textContent=current().text;
  $('action-kit').textContent=current().hardware;
  $('action-list').textContent='Action '+(index+1)+' / '+s.actions.length+' ▾';
  $('progress').style.width=(100*(index+1)/s.actions.length)+'%';
  const last=index===s.actions.length-1;
  $('wide-next').textContent=$('next').textContent=last?'View checks ↓':'Next action →';
  const stop=s.stop || (phase.id==='frame'?'Review only. Keep full-frame printing and power on hold.':'Stop if anything binds. Keep parts supported and unplugged.');
  $('stop').textContent=stop;
  $('wide-stop').textContent=stop;
  renderProgress();
  model(current().scene);
  storeLocation(s.id+(index?'~'+(index+1):''),push);
  top();
}
function action(to){
  if(to===step.actions.length){
    if($('studio').classList.contains('expanded'))$('expand').click();
    const first=$('checks').querySelector('input:not(:checked):enabled') ?? ($('held').hidden?$('continue'):$('held'));
    first.focus();
    $('checks').scrollIntoView({block:'nearest'});
    $('checks').classList.remove('highlight');
    requestAnimationFrame(()=>$('checks').classList.add('highlight'));
    return;
  }
  if(to<0)return previousStep(true);
  openStep(step,to,true,false);
}
function previousStep(last=false){
  const prior=steps[steps.indexOf(step)-1];
  if(prior)openStep(prior,last?prior.actions.length-1:entry(prior).action);
}
function continueToNext(){
  if(missed(step)||!entry(step).marks.every(Boolean))return;
  if(entry(step).blocked){
    const old=entry(step);
    const record=[old.note,'Resolved · '+old.blocked].filter(Boolean).join('\n');
    if(record.length>4000)return panels.note(step,'Shorten the note to leave room for the resolved problem.');
    log.edit(step.id,{blocked:'',note:record});
  }
  const next=steps[steps.indexOf(step)+1];
  if(!next || next.phase!==step.phase) {
    const skipped=phase.steps.find(s=>!complete(s));
    if(skipped)return openStep(skipped);
  }
  if(!next){renderProgress();panels.log();return;}
  if(next.phase!==step.phase){overview(phase);return;}
  if(missed(next))return openStep(missed(next));
  openStep(next,entry(next).action,true);
}
function stopVoice(){
  if(reading)window.speechSynthesis?.cancel();
  reading=false;
  $('speak').setAttribute('aria-pressed','false');
}
function speak(){
  if(reading)return stopVoice();
  if(!window.speechSynthesis)return;
  const line=new SpeechSynthesisUtterance([$('action-title').textContent,$('action-kit').textContent,
    $('instruction').textContent,step?$('stop').textContent:''].filter(Boolean).join('. '));
  line.lang='en';
  line.onend=line.onerror=()=>{reading=false;$('speak').setAttribute('aria-pressed','false');};
  reading=true;
  $('speak').setAttribute('aria-pressed','true');
  window.speechSynthesis.speak(line);
}
$('speak').hidden=!window.speechSynthesis;
$('speak').onclick=speak;
$('home').onclick=()=>overview();
$('help-open').onclick=panels.help;
$('log-open').onclick=panels.log;
$('add-note').onclick=()=>panels.note(step);
$('block').onclick=()=>panels.problem(step,index);
$('details').onclick=()=>panels.details(step,index);
$('action-list').onclick=()=>panels.actions(step,index,actionGroups(step));
$('jump').onchange=e=>openStep(byId(e.target.value));
$('prev').onclick=$('wide-prev').onclick=()=>action(index-1);
$('next').onclick=$('wide-next').onclick=()=>action(index+1);
$('back-step').onclick=()=>previousStep();
$('continue').onclick=continueToNext;
$('preview-next').onclick=()=>{
  const target=steps[steps.indexOf(step)+1];
  if(target)openStep(target);else panels.log();
};
document.addEventListener('keydown',e=>{
  if (!step||$('panel').open||e.ctrlKey||e.metaKey||e.altKey||e.target.matches('input,select,textarea,canvas')) return;
  if(e.key==='ArrowRight')action(index+1);
  if(e.key==='ArrowLeft' && !$('prev').disabled)action(index-1);
  if(e.key.toLowerCase()==='p' && !$('motion').hidden)$('play').click();
  if(e.key.toLowerCase()==='r')speak();
});
function route(){
  const [id,position]=location.hash.slice(1).split('~');
  const s=byId(id);
  if(s)openStep(s,/^[1-9]\d*$/.test(position)?Number(position)-1:entry(s).action,false,false);
  else overview(phaseOf(id.replace(/^plan-/,'')),false);
}
log.onChange(renderProgress);
try { showModel=createStudio(window.MARVIN_ASSEMBLY); }
catch(error){ console.warn('Assembly graphics unavailable',error); }
window.addEventListener('hashchange',route);
route();
