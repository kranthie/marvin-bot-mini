import { pathFor } from './paths.js';

// Compare the centres in robot coordinates, never in the rotated camera's
// frame. Horn holes use the four cardinal positions. Case screws can span
// all three axes. Ignore submillimetre differences in hardware envelopes.
function locations(parts) {
  const centers = parts.map(p=>p.lo.map((lo,i)=>lo + p.span[i]/2));
  const mid = [0,1,2].map(i=>{
    const values = centers.map(c=>c[i]);
    return (Math.min(...values) + Math.max(...values))/2;
  });
  const words = [['rear','front'], ['right','left'], ['lower','upper']];
  return centers.map(c=>[2,0,1].flatMap(i=>{
    const delta = c[i] - mid[i];
    return Math.abs(delta) < .0005 ? [] : [words[i][Number(delta>0)]];
  }).join(' '));
}

export function partNames(parts) {
  const groups = new Map();
  for (const p of parts) {
    // Number the trial screws within their installation group. Frame hardware
    // already includes its joint name but several screws share the same text.
    const key = p.stage ? 'frame/' + p.label : p.group;
    if (!groups.has(key)) groups.set(key,[]);
    groups.get(key).push(p);
  }
  const names = new Map();
  for (const group of groups.values()) {
    const places = locations(group);
    group.forEach((p,i)=>{
      let label = p.label, tag = label.split(' · ')[0];
      let place = places[i];
      if (p.group === 'hip_screws') place = place.replace('left','outer').replace('right','inner');
      if (p.group.startsWith('horn_')) place = place.replace('upper','top').replace('lower','bottom');
      const sign = label.endsWith(' plus') ? '+' : label.endsWith(' minus') ? '−' : null;
      if (sign) {
        tag = sign + ' ' + tag.replace('Forward','Front');
        label = tag + ' · ' + label.split(' · ')[1];
      } else if (p.group === 'cheek') tag = 'Side plate';
      else if (p.stage && group.length > 1) {
        const [type,joint] = label.split(' · ');
        const where = place && places.indexOf(place) === places.lastIndexOf(place) ? place : '#' + (i+1);
        label = [joint,where,type].filter(Boolean).join(' · ');
        tag = [where, type.split(' (')[0].replace(' pan head screw','').replace(' button head screw','')].join(' · ');
      } else if (p.role === 'screw' && !p.stage) {
        label = [place,label].join(' · ');
        tag = [place, label.split(' · ').at(-1)].join(' · ');
      }
      tag = tag.replace(/ r$/, ' R').replace(/ l$/, ' L');
      names.set(p,{label,tag,place,sign});
    });
  }
  return names;
}

// Keep each action framed against the entire row of possible holes. The
// rendered subset advances by one piece at a time in either direction.
// Already-fitted pieces are visible, static, and available for inspection.
export function sceneParts(parts, step) {
  let n = 0;
  return parts.filter(p=>step.visible.includes(p.group) && !step.omit?.test(p.label)).map(p=>{
    const index = step.single?.group === p.group ? n++ : null;
    const active = step.single ? index === step.single.index : step.active.includes(p.group);
    const shown = index === null || index <= step.single.index;
    const travel = pathFor(step,p);
    const framePath = step.still ? [step.start ? travel[0] : travel.at(-1)] : travel;
    const path = active ? framePath : [[0,0,0]];
    return {p, path, framePath, active, shown};
  });
}
