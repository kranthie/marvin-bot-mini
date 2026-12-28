import { frameActions } from './frame-actions.js';
import { trialActions } from './trial-actions.js';

export const phases = [
  {
    id:'knee', title:'Left knee', kind:'Fit trial',
    goal:'Test one joint in two print batches. Check that both servos come back out before printing the shin.',
    groups:[
      ['Plate 1 · Thigh and rails',8,'3 prints · 2 STS3250 servos · 12 M2 × 5 screws'],
      ['Plate 2 · Shin and side plate',8,'2 more prints · 1 ankle servo · 8 M2 × 5 and 8 M3 × 8 screws'],
      ['Take apart and inspect',2,'Recover all 28 screws. Record wear, clearance and any interference.'],
    ],
  },
  {
    id:'torso', title:'Torso', kind:'Fit trial',
    goal:'Check the alternate shoulders and neck with a compact driver. Leave electronics, leads and covers off.',
    groups:[
      ['Plate 3 · Torso kit',1,'11 prints · 2 STS3250 servos · 1 STS3215 · 20 case screws'],
      ['Left shoulder',6,'Rear seats, servo, inner screw paths and rails'],
      ['Right shoulder',6,'Repeat on the opposite side of the torso'],
      ['Neck yaw',4,'Check the STS3215 screw type and the lower driver path'],
      ['Remove and inspect',3,'Neck first, then the right and left shoulders'],
    ],
  },
  {
    id:'frame', title:'Full frame', kind:'Design review',
    goal:'Explore how the standard parts relate. The drawings are for review only. The standard mounts trap 21 servo cases.',
    groups:[
      ['Pelvis and legs',7,'Hip brackets, thighs, shins, ankles and feet'],
      ['Torso and electronics',1,'Rear window, boards, computer and pack'],
      ['Arms and hands',5,'Shoulder yokes, arms, wrist and fingers'],
      ['Neck and head',2,'Yoke, lens position and camera ribbon'],
      ['Outer covers',3,'Limb, torso and head shells'],
    ],
  },
];

export function makePlan(steps) {
  return phases.map(phase=>{
    const list = steps.filter(s=>s.phase===phase.id);
    let offset=0;
    const groups = phase.groups.map(([title,count,kit],index)=>{
      const group = {title,kit,index,steps:list.slice(offset,offset+count)};
      offset+=count;
      return group;
    });
    if (list.length!==offset) throw Error('Update the step map for '+phase.id);
    const ordered = groups.flatMap(g=>g.steps.map(s=>({
      ...s,group:g.index,number:list.indexOf(s)+1,summary:s.actions,
      actions:s.phase==='frame' ? frameActions(s) : trialActions(s),
    })));
    return {...phase,steps:ordered,groups:groups.map(g=>({...g,steps:ordered.filter(s=>s.group===g.index)}))};
  });
}

export const passed = entry=> !entry.blocked && entry.marks.every(Boolean);

export function resumeTarget(steps,list,{entries,last}) {
  const incomplete = s=>!passed(entries[s.id]);
  const saved = list.find(s=>s.id===last && incomplete(s));
  const problem = list.find(s=>entries[s.id].blocked);
  const target = problem ?? (saved && !prerequisite(steps,saved,entries) ? saved : list.find(incomplete));
  if (!target) return list[0];
  return prerequisite(steps,target,entries) ?? target;
}

// Let the builder explore every drawing. Only bench progress is conditional.
// A previous recorded problem takes priority over an unanswered check.
export function prerequisite(steps,step,entries) {
  if (step.phase==='frame') return;
  const earlier = steps.slice(0,steps.indexOf(step));
  return earlier.find(s=>entries[s.id].blocked) ??
    earlier.find(s=>(s.phase!==step.phase || s.group!==step.group) && !passed(entries[s.id]));
}

export function actionGroups(step) {
  const groups=[];
  for(const [i,action] of step.actions.entries()){
    const group = action.sourceId || step.id;
    const title = action.menu || (action.scene.still || action.scene.reverse || /^refit/i.test(action.title) ? action.title : step.title);
    const key = group + '/' + title;
    if (groups.at(-1)?.key!==key) groups.push({key,from:i,title});
    groups.at(-1).to=i;
  }
  return groups;
}
