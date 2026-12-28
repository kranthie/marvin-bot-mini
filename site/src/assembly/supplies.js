import {partAnchor, storageKey, unpack} from '../scripts/checklist-state.js';

const $ = id=>document.getElementById(id);
const titles = {
  'buy/sts3250':'Feetech STS3250-C002',
  'buy/sts3215':'Feetech STS3215-C018',
  'buy/filament-pa-cf':'Black PAHT-CF',
  'buy/filament-petg':'White PETG',
  'buy/filament-petg-black':'Black PETG',
  'buy/filament-tpu':'TPU 95A',
  'buy/hardware':'Hardware kit',
};
function itemTitle(id,item) {
  if (titles[id]) return titles[id];
  return item.name.length>55 ? item.name.split(/[,;]|: /)[0] : item.name;
}
function checklist() {
  try {
    const saved=localStorage.getItem(storageKey);
    return saved ? unpack(saved) : {};
  } catch { return {}; }
}
function download(id,label) {
  const a=$('plate-'+id).cloneNode(true);
  a.removeAttribute('id');
  if(label) a.querySelector('span').textContent=label;
  return a;
}
function anchor(key) {
  const href='../checklist/#'+partAnchor(key);
  return document.documentElement.hasAttribute('data-offline') ?
    new URL(href,document.querySelector('link[rel=canonical]').href).href : href;
}

export function createSupplies({plan,show,node,button,close,complete}) {
  const {plates,kits,items,filament}=JSON.parse($('inventory').textContent);
  const phases=id=>plan.find(phase=>phase.id===id);
  const plateFor = (phase,group)=>phase==='knee' && group<2?plates[group]:phase==='torso' && group===0?plates[2]:null;
  const condition=plate=>{
    const knee=phases('knee');
    if(plate.id===2 && !knee.groups[0].steps.every(complete)) return 'After Plate 1 passes';
    if(plate.id===3 && !knee.steps.every(complete)) return 'After the knee trial passes';
    return '';
  };
  function budget() {
    const {trials,frame,spool,shortfall}=filament;
    return 'The three trial plates use about '+trials+' g. Including the '+frame+' g standard frame, '+
      (shortfall>0?'that exceeds the '+spool.toLocaleString('en-US')+' g spool by about '+shortfall+' g':'check the '+spool+' g spool')+
      ' before supports and purge. Check your sliced total before printing the torso.';
  }

  function quickLink(plate) {
    const a=download(plate.id,'Plate '+plate.id+' · 3MF');
    a.className='download';
    a.setAttribute('aria-label','Download Plate '+plate.id+' · '+plate.title+' · 3MF');
    return a;
  }
  function plateList(phase,prints) {
    const list=node('div','','plates');
    for(const plate of plates) {
      if(phase && plate.phase!==phase) continue;
      const matched=plate.parts.filter(n=>!prints || prints.includes(n));
      if(!matched.length) continue;
      const card=node('div','','plate');
      const line=node('div','','plate-line');
      const desc=node('div','');
      desc.append(node('strong',plate.title),node('small',plate.parts.length+' prints · '+plate.solid_g+' g solid'));
      line.append(desc,quickLink(plate));
      card.append(line,node('p',plate.when));
      const files=node('details','');
      files.append(node('summary','Parts on this plate · '+plate.parts.length));
      for(const part of plate.parts) {
        const row=node('div','','print-name');
        row.append(node('span',plate.labels[part]),node('code','fit_only_'+part+'.stl'));
        files.append(row);
      }
      card.append(files);
      list.append(card);
    }
    list.append(node('p','Geometry only · 220 × 220 mm bed. Import in millimetres at 100% as separate objects. Preserve orientation, select your black PAHT-CF profile and preview supports and bed clearance. Print each plate once.','slicer-note'));
    list.append(download('report'));
    return list;
  }
  function bomLine(row,saved) {
    const {id,use,qty}=row, item=items[id];
    const el=node('details','','bom-row');
    const summary=node('summary','');
    const label=node('span',itemTitle(id,item),'part-title');
    const status=saved[id]?.inHand?'In hand':saved[id]?.ordered?'Ordered':'';
    if(status) label.append(node('span',status,'stock-status'));
    summary.append(label);
    if(qty!==null) summary.append(node('strong','× '+qty,'unit-count'));
    const useLabel=node('span',use,'use');
    summary.append(useLabel);
    el.append(summary);
    const body=node('div','','bom-note');
    if(item.name!==itemTitle(id,item)) body.append(node('p',item.name));
    if(item.detail) body.append(node('p',item.detail));
    const spare=item.spares?' + '+item.spares+' spare'+(item.spares===1?'':'s'):'';
    const count=id==='buy/hardware'?'1 mixed kit':item.qty+spare;
    body.append(node('small',item.group+' · Full BOM '+count));
    const link=node('a','Open checklist item ↗');
    link.href=anchor(id);
    link.target='_blank';
    link.rel='noopener';
    body.append(link);
    el.append(body);
    return el;
  }

  function bill(scope) {
    const {rows,prints}=kits[scope];
    const sheet=node('div','','bom-sheet');
    const saved=checklist();
    if(prints.length) {
      sheet.append(node('h3','Fit-only prints · '+prints.length));
      const names=node('div','','print-tags');
      for(const part of prints) {
        const plate=plates.find(p=>p.parts.includes(part));
        const tag=node('span',plate.labels[part]);
        tag.prepend(node('b','P'+plate.id));
        names.append(tag);
      }
      sheet.append(names);
    }
    const purchased=rows.filter(r=>r.id.startsWith('buy/'));
    const made=rows.filter(r=>r.id.startsWith('make/'));
    const groups=new Map();
    for(const row of [...purchased,...made]) {
      const key=scope==='frame'?(row.id.startsWith('make/')?'Prints · ':'')+items[row.id].group:
        row.id.startsWith('make/')?'Standard printed parts':'BOM items';
      if(!groups.has(key)) groups.set(key,[]);
      groups.get(key).push(row);
    }
    for(const [name,group] of groups) {
      const fold=scope==='frame';
      const section=node(fold?'details':'div','','inventory-group');
      section.append(node(fold?'summary':'h3',name+' · '+group.length));
      for(const row of group) section.append(bomLine(row,saved));
      sheet.append(section);
    }
    return sheet;
  }
  function open(phase,step,view=step?'step':phase?.id??'plates') {
    const tabs=node('div','','supply-tabs');
    tabs.setAttribute('role','group');
    tabs.setAttribute('aria-label','Parts list');
    const choices=[['plates','All 3MFs'],...plan.map(p=>[p.id,p.title])];
    if(step) choices.unshift(['step','Step '+step.number]);
    for(const [key,label] of choices) {
      const tab=button(label,()=>open(phase,step,key));
      tab.setAttribute('aria-pressed',String(view===key));
      tabs.append(tab);
    }
    const content=[tabs];
    const p=view==='step'?phase:phases(view);
    const current=view==='step'?step:null;
    if(!p) {
      content.push(node('h3','Print in order · Unpowered fit trials'),
        node('p',budget(),'notice'),plateList());
    } else {
      const scope=current?.id ?? p.id;
      content.push(node('h3',current?p.title+' · '+current.title:p.title+' · '+p.kind));
      if(p.id==='frame') {
        content.push(node('p','Design review only. Keep full-frame printing and power on hold. Standard prints differ from the fit kit.','notice'));
      } else {
        if(p.id==='torso') content.push(node('p',budget(),'notice'));
        if(!current || current.prints || current.id==='torso-overview') {
          content.push(plateList(p.id,current?kits[scope].prints:null));
        }
      }
      content.push(node('p',current?'Quantities cover this step, including parts already fitted. Expand an item for the full BOM and checklist.':
        'Phase totals count reused parts once. Expand an item for specs, spares and checklist status.','bom-intro'),bill(scope));
      if(current) content.push(button('View '+p.title+' phase BOM',()=>open(phase,step,p.id)));
    }
    content.push(button(step?'Back to step '+step.number:'Back to guide',close,'primary'));
    const wasOpen=$('panel').open;
    show('BOM & print plates',...content);
    if(wasOpen) tabs.querySelector('[aria-pressed=true]').focus({preventScroll:true});
  }
  function groupLink(phase,group) {
    const plate=plateFor(phase,group);
    if(!plate)return;
    const row=node('div','','group-plate');
    row.append(quickLink(plate),node('small',condition(plate) || plate.solid_g+' g · Black PAHT-CF'));
    if(plate.id===3)row.append(node('small',budget(),'spool-warning'));
    return row;
  }
  function controls(phase,step) {
    $('supplies-open').onclick=()=>open(phase,step);
    $('phase-bom').hidden=!phase;
    $('phase-bom').onclick=()=>open(phase);
    const bar=$('step-supplies');
    bar.replaceChildren();
    if(!step)return;
    bar.append(button('Step BOM · '+kits[step.id].rows.length,()=>open(phase,step)));
    if(step.prints || step.id==='torso-overview') {
      const plate=plateFor(phase.id,step.group);
      bar.append(quickLink(plate));
      if(plate.id===3)bar.append(node('small',budget(),'spool-warning'));
    } else {
      bar.append(button('Phase BOM',()=>open(phase,step,phase.id)));
    }
  }
  return {controls,groupLink,open};
}
