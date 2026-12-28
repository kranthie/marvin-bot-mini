// All log data is local. User notes and imported content are always plain text.
import {createSupplies} from './supplies.js';
const $ = id=>document.getElementById(id);
function node(tag,text,css='') {
  const element=document.createElement(tag);
  element.textContent=text;
  element.className=css;
  return element;
}
function button(text,fn,css='') {
  const b=node('button',text,css);
  b.onclick=fn;
  return b;
}
function show(title,...items) {
  $('dialog-title').textContent=title;
  $('body').replaceChildren(...items);
  if (!$('panel').open) $('panel').showModal();
  $('panel').scrollTop=0;
}
function close() { $('panel').close(); }
function field(label,value,maxLength=4000) {
  const row=node('label',label);
  const input=node('textarea','');
  input.maxLength=maxLength;
  input.rows=3;
  input.value=value;
  row.append(input);
  return [row,input];
}
function reference(step) {
  const a=node('a','Read the illustrated reference ↗');
  const site=document.querySelector('link[rel=canonical]').href;
  a.href=document.documentElement.hasAttribute('data-offline')?new URL(step.ref,site):step.ref;
  a.target='_blank';
  a.rel='noopener';
  return a;
}
function sendFile(json) {
  const link=document.createElement('a');
  link.href=URL.createObjectURL(new Blob([json],{type:'application/json'}));
  link.download='marvin-mini-fit-log-'+new Date().toISOString().slice(0,10)+'.json';
  link.click();
  setTimeout(()=>URL.revokeObjectURL(link.href),30000);
}

export function createPanels({log,steps,plan,entry,complete,phaseOf,openStep,overview,renderProgress}) {
  const supplies=createSupplies({plan,show,node,button,close,complete});
  $('close').onclick=close;
  function save(s,patch) {
    log.edit(s.id,patch);
    close();
    renderProgress();
  }
  const name=s=>phaseOf(s.phase).title+' · '+s.number+'. '+s.title;
  function note(s,hint='') {
    const initial=entry(s).note;
    const [label,area]=field('Step notes',initial);
    area.placeholder='Clearance, wear, screw engagement or first contact…';
    const info=node('p',hint||'Include any observations you want to find in your fit log.');
    show(name(s),info,label,button('Save note',()=>{
      if(initial!==entry(s).note){
        info.textContent='This note changed in another tab. Copy your draft before reopening the note.';
        return;
      }
      save(s,{note:area.value});
    },'primary'));
    area.focus();
  }
  function problem(s,index) {
    const original=entry(s).blocked;
    const label=node('label','What happened?');
    const select=node('select','');
    for (const cause of ['Part binds','Holes misaligned','Driver obstructed','Case trapped','Damaged print','Other']) {
      select.add(new Option(cause,cause));
    }
    label.append(select);
    const [cause,...rest]=original.split(' — ');
    if(original)select.value=[...select.options].some(o=>o.value===cause)?cause:'Other';
    const [details,area]=field('Contact point or observation (optional)',rest.join(' — '),3900);
    area.placeholder='For example, the rear rail lifts at the upper hole.';
    const action=original?entry(s).action:index;
    const summary=node('p',name(s)+' · Action '+(action+1)+' · '+s.actions[action].title);
    const warning=node('p','This opens the checks again. Correct the problem, repeat the checks and choose Recheck passed to resolve it.');
    show('Record a problem',summary,label,details,warning,button('Mark blocked',()=>{
      if(original!==entry(s).blocked) {
        warning.textContent='The problem changed in another tab. Copy your draft and reopen this step.';
        return;
      }
      const blocked=[select.value,area.value.trim()].filter(Boolean).join(' — ');
      save(s,{blocked,marks:s.checks.map(()=>false),action});
    },'primary'));
    if(original)$('body').append(button('Return to blocked action',()=>openStep(s,action)));
  }
  function details(s,index) {
    const list=node('ol','');
    for(const action of s.summary)list.append(node('li',action));
    const group=phaseOf(s.phase).groups[s.group];
    show(name(s),node('p',s.brief),node('h3',group.title),node('p',group.kit),
      button('View step BOM'+(s.phase==='frame'?'':' & print plates'),()=>supplies.open(phaseOf(s.phase),s)),
      node('h3','For this step'),node('p',s.hardware),list,
      ...(s.stop?[node('p',s.stop,'notice')]:[]),reference(s),
      button('Back to action '+(index+1),close,'primary'));
  }
  function actions(s,index,groups) {
    const content=node('div','','action-menu');
    const current=groups.findIndex(g=>index>=g.from&&index<=g.to);
    groups.forEach(({from,to,title},k)=>{
      if(from===to) {
        const b=button((from+1)+'. '+s.actions[from].title,()=>openStep(s,from,true,false));
        if(from===index)b.setAttribute('aria-current','step');
        content.append(b);
        return;
      }
      const box=node('details','');
      box.open=k===current||s.actions.length<=8;
      box.append(node('summary',(from+1)+'–'+(to+1)+' · '+title));
      for(let i=from;i<=to;i++){
        const b=button((i+1)+'. '+s.actions[i].title,()=>openStep(s,i,true,false));
        if(i===index)b.setAttribute('aria-current','step');
        box.append(b);
      }
      content.append(box);
    });
    show('Choose an action',node('p',name(s)),content);
    content.querySelector('[aria-current]')?.scrollIntoView({block:'nearest'});
  }
  function fitLog() {
    const blocked=steps.filter(s=>entry(s).blocked);
    const remarks=steps.filter(s=>entry(s).note&&!entry(s).blocked);
    const last=steps.find(s=>s.id===log.state.last);
    const rows=node('div','','log-rows');
    const line=(s,prefix,info,css='')=>{
      const b=button(prefix+name(s),()=>openStep(s),css);
      if(info)b.append(node('small',info));
      rows.append(b);
    };
    if(blocked.length)rows.append(node('h3','Blocked · '+blocked.length));
    for (const s of blocked) {
      const data=entry(s);
      line(s,'','Action '+(data.action+1)+' · '+data.blocked+(data.note?'\n'+data.note:''),'attention');
    }
    if(last&&!entry(last).blocked)line(last,'Last session · ','Action '+(entry(last).action+1)+' · '+last.actions[entry(last).action].title);
    for(const p of new Set(steps.map(s=>s.phase))) {
      const phase=phaseOf(p);
      const next=phase.steps.find(s=>!complete(s));
      const count=phase.steps.filter(complete).length;
      rows.append(button(phase.title+' · '+count+'/'+phase.steps.length+(next?' · Go to step '+next.number:' · Review'),
        ()=>next?openStep(next):overview(phase)));
    }
    if(remarks.length)rows.append(node('h3','Notes'));
    for(const s of remarks)line(s,'',entry(s).note);
    for(const [id,data] of Object.entries(log.state.archived)){
      if(data.note||data.blocked)rows.append(node('p','Previous step '+id+' · '+[data.blocked,data.note].filter(Boolean).join(' · ')));
    }
    const nav=node('div','','between');
    nav.append(button('Export log',()=>sendFile(log.exportJSON()),'primary'),button('Import log',()=>$('file').click()));
    show('Fit log',node('p',log.warning||'Checks and notes stay in this browser. Export a backup before switching devices or opening a separate offline copy.'),nav,rows);
  }
  $('file').onchange=async e=>{
    const file=e.target.files[0];
    e.target.value='';
    if(!file)return;
    try {
      if(file.size>4000000)throw Error();
      const parsed=log.parseBackup(await file.text());
      const all=Object.values(parsed.entries);
      const caption=all.filter(x=>x.blocked).length+' blocked · '+all.filter(x=>x.note).length+' notes · '+all.filter(x=>x.marks.every(Boolean)&&!x.blocked).length+' checked';
      const before=log.exportJSON();
      const message=node('p','This will replace the current fit log in this browser.');
      show('Import '+file.name,node('p',caption),message,
        button('Export current log first',()=>sendFile(log.exportJSON())),
        button('Replace current log',()=>{
          if(before!==log.exportJSON()){
            message.textContent='The current log changed. Review it before importing again.';
            return;
          }
          log.replace(parsed);close();overview();
        },'primary'),button('Cancel',fitLog));
    } catch {
      show('Could not import',node('p','Select a valid Mini fit log under 4 MB. Your observations are unchanged.'),button('Back to log',fitLog));
    }
  };
  function help() {
    show('Using the guide',
      node('p','Choose a phase to see its parts and steps. Start with Plate 1. The full frame is a design review only.'),
      node('h3','BOM & plates'),
      node('p','Download the 3MF for each trial from its preparation step. The files contain geometry only. Keep the CAD fit report with the set. Use Step BOM for the items on the bench and Phase BOM for totals. In hand and Ordered come from your checklist in this browser.'),
      node('h3','At the bench'),
      node('p','Use Next action to follow individual screws and parts. Open the action number to jump. A check records a physical observation. Report a problem to save the action and return to it from the fit log. Preview never passes a step.'),
      node('h3','3D controls'),
      node('p','Drag to rotate and pinch or scroll to zoom. Tap a part and choose Focus part or Isolate. The compass shows the robot’s front, left and up. Orange highlights the active part. A wiring trace shows the fitted route at zero pose only.'),
      node('h3','Keyboard and audio'),
      node('p','Use ← and → for actions, P for motion and R to read the instruction when supported. With the model focused, arrows rotate and + or − zoom. Esc closes a panel or expanded view.'),
      node('p','The offline file includes the 3D guide. Reference links need internet access. Your browser controls speech availability and storage.'),
      button('Back to guide',close,'primary'));
  }
  return {close,details,problem,actions,note,log:fitLog,help,supplies};
}
