// Build the public guide inventory from the same catalog as Parts checklist.
// Do this in Astro so a missing item stops the site build, not a bench session.
import {frameBom, frameStock, frameHardwareSummary} from './frame-bom.js';
import {trialBom, trialPhaseBom, trialPrints} from './trial-bom.js';

const sequence = [
  ['knee','Thigh and rails','Start here. Check both cases can come out before printing Plate 2.'],
  ['knee','Shin and side plate','Print only after the thigh fit and removal checks pass.'],
  ['torso','Torso, rails and seats','Print only after the knee trial passes. Check your driver first.'],
];

function frameTotals(steps) {
  const totals = new Map();
  function add({id,qty,use},number) {
    if (!totals.has(id)) totals.set(id,{id,qty:null,drawings:[],notes:[]});
    const row=totals.get(id);
    if (qty!==null) row.qty=(row.qty??0)+qty;
    if (number) row.drawings.push(number);
    if (!number || id.startsWith('make/')) row.notes.push(use);
  }
  for(const s of steps) for(const item of frameBom(s)) add(item,Number(s.id.slice(6)));
  for(const item of frameStock) add(item);
  return [...totals.values()].map(({id,qty,drawings,notes})=>{
    if(id==='buy/hardware') return {id,qty,use:frameHardwareSummary};
    if(drawings.length) notes.unshift((drawings.length===1?'Drawing ':'Drawings ')+drawings.join(', ')+'.');
    return {id,qty,use:notes.join(' ')};
  });
}

export function inventory(catalog,manifest,steps,reframe) {
  if (manifest.length!==sequence.length) throw Error('Update the guide plate sequence');
  const plates=manifest.map((plate,i)=>{
    const [phase,title,when]=sequence[i];
    if (plate.id!==i+1 || !/^[a-z0-9-]+\.3mf$/.test(plate.file) ||
        !plate.parts.every(name=>plate.labels?.[name])) throw Error('Invalid plate '+plate.id);
    return {...plate,title,phase,when};
  });
  const items=Object.fromEntries(catalog.map(({key,name,qty,spares,group,detail})=>{
    // The workbook predates the revised shell screw counts and material choices.
    if(key==='buy/hardware') name='Assorted fasteners and straps';
    if(key.startsWith('buy/filament-') || key==='buy/hardware') detail='';
    return [key,{name,qty,spares,group,detail}];
  }));
  const kits={};
  function kit(scope,phase,rows,prints) {
    if (!rows?.length || new Set(rows.map(r=>r.id)).size!==rows.length) {
      throw Error('Missing or duplicate BOM rows in '+scope);
    }
    for (const {id,qty,use} of rows) {
      if (!items[id] || !use?.trim() || (qty!==null && (!Number.isInteger(qty) || qty<1 || qty>items[id].qty))) {
        throw Error('Check BOM item '+scope+' / '+id);
      }
    }
    for(const name of prints) {
      if (plates.filter(p=>p.phase===phase && p.parts.includes(name)).length!==1) {
        throw Error('No unique trial plate for '+name+' in '+scope);
      }
    }
    kits[scope]={rows,prints};
  }
  for (const step of steps) {
    const review=step.phase==='frame';
    kit(step.id,step.phase,review?frameBom(step):trialBom(step),review?[]:trialPrints(step));
  }
  for (const phase of ['knee','torso']) {
    kit(phase,phase,trialPhaseBom(phase),plates.filter(p=>p.phase===phase).flatMap(p=>p.parts));
  }
  kit('frame','frame',frameTotals(steps.filter(s=>s.phase==='frame')),[]);
  const stock=reframe.match(/\| Black PAHT-CF \| ([\d,]+) g \| ([\d,]+) g \|/);
  if(!stock) throw Error('Check the PAHT-CF stock table for the fit plates');
  const [frame,spool]=stock.slice(1).map(n=>Number(n.replaceAll(',','')));
  const trials=plates.reduce((sum,plate)=>sum+plate.solid_g,0);
  const filament={frame,spool,trials:Math.round(trials),shortfall:Math.round(frame+trials-spool)};
  return {items,plates,kits,filament};
}
