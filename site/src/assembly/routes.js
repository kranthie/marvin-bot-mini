// The wiring is from the complete robot at zero pose. Never suggest that it
// moves with an exploded part or belongs in an unpowered trial.
import * as THREE from 'three';

export function createRoutes(scene, data = [], request) {
  const button = document.getElementById('wires');
  const label = document.getElementById('wire-info');
  const group = new THREE.Group();
  scene.add(group);
  const material = new THREE.MeshBasicMaterial({
    color:0x67ecc7, depthTest:false, depthWrite:false, transparent:true, opacity:.88,
  });
  const cache = new Map();
  function cable(route) {
    if (!cache.has(route)) {
      const curve = new THREE.CurvePath();
      const pts = route.points.map(p=>new THREE.Vector3(...p));
      for (let i=1;i<pts.length;i++) {
        if (!pts[i-1].equals(pts[i])) curve.add(new THREE.LineCurve3(pts[i-1],pts[i]));
      }
      const geometry = new THREE.TubeGeometry(curve, Math.max(16,pts.length*3),
        route.kind === 'ribbon' ? .002 : .00135,6,false);
      const mesh = new THREE.Mesh(geometry, material);
      mesh.renderOrder = 4;
      cache.set(route,mesh);
    }
    return cache.get(route);
  }
  let enabled = false, hidden = false;
  function refresh() {
    group.visible = enabled && !hidden && group.children.length>0;
    button.setAttribute('aria-pressed',String(group.visible));
    button.disabled = hidden;
    label.hidden = !group.visible;
    button.title = hidden ? 'Return the parts to their seated positions to show wiring' : 'Toggle fitted routes at zero pose';
    request();
  }
  button.onclick=()=>{enabled=!enabled;refresh();};
  return {
    show(step) {
      group.clear();
      const routes = step.routes ? data.filter(route=>step.routes.test(route.name)) : [];
      for (const route of routes) group.add(cable(route));
      enabled = Boolean(step.showRoutes);
      button.hidden = !routes.length;
      const names = routes.map(r=>r.name).join(' · ');
      label.textContent = routes.length === 1 ? names + ' · seated reference' : routes.length + ' cable routes · seated reference';
      label.title = names;
      refresh();
    },
    update(hide) { if (hidden!==hide) { hidden=hide;refresh(); } },
  };
}
