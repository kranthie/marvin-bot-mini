// Treat URL fragments as optional hints. A bad parameter should never pass
// undefined geometry or a non-finite time into inverse kinematics.
export function parseViewerLink(hash, {views, wireTypes, skills, stepCount}) {
  const params = new URLSearchParams(hash.replace(/^#/, ''));
  const known = (key, options) => Object.hasOwn(options, params.get(key)) ? params.get(key) : null;
  const view = known('view', views), skill = known('skill', skills);
  const requested = params.get('tab');
  const step = Number(params.get('step'));
  const validStep = Number.isInteger(step) && step > 0 && step <= stepCount;
  let tab = ['layers', 'assembly', 'skills', 'joints'].includes(requested) ? requested : null;
  if (view) tab = 'layers';
  else if (skill) tab = 'skills';
  else if (!tab && validStep) tab = 'assembly';
  const time = Number(params.get('t'));
  return {
    tab, view, wire:known('wire', wireTypes) ?? 'all',
    step:tab === 'assembly' && validStep ? step - 1 : null,
    skill:tab === 'skills' ? skill : null,
    time:tab === 'skills' && params.has('t') && Number.isFinite(time) && time >= 0 ? time : null,
    pause:tab === 'skills' && params.get('pause') === '1',
    camera:params.get('cam'),
  };
}

// Hide/explode controls belong to Layers. Preserve them when exploring
// assembly or motion, without changing the robot the IK solver sees.
const assembled = {show:null, colour:'real', focus:[], xray:0, explode:0};
export function activeLayers(state) {
  return state.tab === 'layers' ? state : assembled;
}

// While scrubbing, keep the last frame reachable. Only playing wraps time.
export function skillTime(seconds, dt, duration) {
  return dt > 0 ? (seconds + dt) % duration : Math.min(duration, Math.max(0, seconds));
}

// The support polygon can grow from four corners to eight, then shrink
// or disappear entirely. setFromPoints alone never resizes a Three buffer.
export function updateSupportOutline(geometry, hull, stair) {
  const positions = geometry.getAttribute('position');
  hull.forEach(([x, y], i) => positions.setXYZ(i, x, y, 0.003 + (stair && x > stair.x ? stair.h : 0)));
  positions.needsUpdate = true;
  geometry.setDrawRange(0, hull.length);
  geometry.computeBoundingSphere();
}
