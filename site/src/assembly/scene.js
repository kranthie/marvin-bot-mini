import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { decodeBin, partGeometry, renderOnDemand } from '../scripts/marvin-render.js';
import { atPosition, driverMount } from './paths.js';
import { partNames, sceneParts } from './scene-parts.js';
import { createCompass } from './compass.js';
import { createRoutes } from './routes.js';

const $ = id => document.getElementById(id);
const views = {front:[1,0,0], back:[-1,0,0], left:[0,1,0], right:[0,-1,0], top:[0,0,1]};
const vec = (...xyz) => new THREE.Vector3(...xyz);
const pressed = id => $(id).getAttribute('aria-pressed') === 'true';
const toggle = (id, on = !pressed(id)) => $(id).setAttribute('aria-pressed', String(on));
const colors = {print:0x8498b2, servo:0x319fbb, seat:0xe1a356, shell:0xb8c3d0,
  other:0x86bcac, screw:0xd8e3ed, active:0xff9c32, selected:0xffbd57, ghost:0x8daccb};

export function createStudio(data) {
  const buffer = decodeBin(data);
  const host = $('scene');
  const renderer = new THREE.WebGLRenderer({antialias:true, alpha:true});
  const canvas = renderer.domElement;
  canvas.tabIndex = 0;
  canvas.setAttribute('aria-label','Assembly model. Drag or use arrow keys to rotate. Zoom with + and −.');
  host.append(canvas);
  const scene = new THREE.Scene();
  const names = partNames(data.parts);
  const compass = createCompass($('stage'));
  // Fixed work lights avoid compiling an environment map on first load.
  scene.add(new THREE.HemisphereLight(0xe7f2ff, 0xd7e2fc, 1.4));
  for (const [x,y,z,brightness] of [[3,-2,4,2.05],[-2,1,2,1.35],[1,2,-2,.52]]) {
    const lamp = new THREE.DirectionalLight(0xffffff,brightness);
    lamp.position.set(x,y,z);
    scene.add(lamp);
  }
  const camera = new THREE.OrthographicCamera(-1,1,1,-1,0.001,10);
  camera.up.set(0,0,1);
  camera.position.set(2,0,0);
  const controls = new OrbitControls(camera, canvas);
  const focusOption = new Option('Focus part','focus');
  focusOption.disabled = true;
  $('camera').add(focusOption);
  controls.zoomToCursor = true;
  controls.minZoom = 0.22;
  controls.maxZoom = 24;
  const materials = {};
  for (const [key, color] of Object.entries(colors)) {
    materials[key] = new THREE.MeshLambertMaterial({
      color,
      ...(key === 'ghost' && {transparent:true, opacity:.14, depthWrite:false}),
    });
  }
  const outlines = new THREE.LineBasicMaterial({color:0x0b1627,transparent:true,opacity:.45});
  const trails = new THREE.Group();
  scene.add(trails);
  const dashed = new THREE.LineDashedMaterial({
    color:0xffd191, dashSize:.0025, gapSize:.0015, transparent:true, opacity:.9, depthWrite:false,
  });
  function tracePaths() {
    for (const line of trails.children) line.geometry.dispose();
    trails.clear();
    if (step.still || step.overview || step.phase === 'frame') return;
    for (const {userData:{p,center,active,path}} of items) {
      // Trace the host once when the case and its fasteners move together.
      if (!active || (step.active.length > 1 && p.group !== step.active[0])) continue;
      const points = path.map(xyz => vec(...xyz).multiplyScalar(.001).add(center));
      const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points),dashed);
      line.computeLineDistances();
      line.renderOrder = 1;
      trails.add(line);
    }
  }
  // One compact driver at a time. Its grip and shaft match the loaded
  // cylinders in cad.torso_fit.driver_path. These are tool envelopes only.
  const driver = new THREE.Group();
  for (const [diameter,length,start,color] of [[3,9,0,0xd9e2f2],[10,19,9,0x50dfac]]) {
    const shape = new THREE.CylinderGeometry(diameter/2000,diameter/2000,length/1000,24);
    const cylinder = new THREE.Mesh(shape,new THREE.MeshLambertMaterial({color}));
    cylinder.position.y = (start + length/2)/1000;
    driver.add(cylinder);
  }
  scene.add(driver);
  let sockets = [];
  function placeDriver() {
    const mesh = step.single ? sockets[0] : sockets[$('driver').value];
    driver.visible = !!mesh && !pressed('isolate');
    if (!driver.visible) return;
    const {p,path} = mesh.userData;
    const {head,direction} = driverMount(p,path);
    driver.position.fromArray(head).add(mesh.position);
    driver.quaternion.setFromUnitVectors(vec(0,1,0),vec(...direction));
  }
  const meshes = new Map();
  function meshFor(p) {
    if (!meshes.has(p)) {
      const geometry = partGeometry(p, buffer);
      geometry.computeBoundingBox();
      const mesh = new THREE.Mesh(geometry, materials[p.role]);
      mesh.userData = {p, center:geometry.boundingBox.getCenter(vec())};
      meshes.set(p, mesh);
    }
    return meshes.get(p);
  }

  let step, items = [], framing = [], selected, tags = [], playing = false, position = 0;
  let width, height, extent = [1,1];
  const loop = renderOnDemand(host, controls, resize, (_, dt) => {
    if (playing) {
      const seconds = items.some(m => m.userData.path.length > 2) ? 5 : 2.7;
      move(position + (step.reverse ? -1 : 1) * Math.min(.1, dt) / seconds);
      if (position === (step.reverse ? 0 : 1)) play(false);
    }
    renderer.render(scene, camera);
    compass(camera);
    layoutTags();
    return playing;
  });

  const routes = createRoutes(scene, data.routes, () => loop.request());
  const stops = document.createElement('div');
  stops.className = 'driver-stops';
  stops.setAttribute('role','group');
  stops.setAttribute('aria-label','Driver positions');
  $('position').after(stops);
  for (const [i,name] of ['Entry','Turn','Align','Seat'].entries()) {
    const stop = document.createElement('button');
    stop.type = 'button';
    stop.textContent = name;
    stop.onclick = () => { move(i/3); play(false); };
    stops.append(stop);
  }

  function resize() {
    width = host.clientWidth || 1;
    height = host.clientHeight || 1;
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.setSize(width, height, false);
    const sideSpace = width < 520 && pressed('labels') && !pressed('isolate') ? (step?.overview ? 1.45 : 1.18) : 1;
    const padding = step?.still && !step.active.length ? .54 : .61;
    const half = padding * Math.max(extent[1], extent[0] * sideSpace * height / width);
    camera.top = half;
    camera.bottom = -half;
    camera.right = half * width / height;
    camera.left = -camera.right;
    camera.updateProjectionMatrix();
  }

  // Fit both ends and every waypoint, keeping the camera still during playback.
  function fit() {
    const view = $('camera').value;
    const focus = view === 'focus' && selected;
    const direction = focus ? camera.position.clone().sub(controls.target).normalize()
      : vec(...(views[view] ?? step.eye)).normalize();
    const right = view === 'top' ? vec(0,1,0) : vec().crossVectors(camera.up, direction).normalize();
    const up = vec().crossVectors(direction, right);
    const bounds = new THREE.Box3();
    for (const mesh of framing) {
      const {p,framePath} = mesh.userData;
      const path = pressed('isolate') || focus ? mesh.userData.path : framePath;
      if ((pressed('isolate') || focus) && mesh !== selected) continue;
      if (!pressed('isolate') && view === 'guide' && step.focus && !step.focus.includes(p.group)) continue;
      const box = mesh.geometry.boundingBox.clone();
      if (path.length > 2 && p.role === 'screw' && !pressed('isolate')) {
        // Leave room for the grip at both screw heads, even when switching.
        const {head,direction} = driverMount(p,path);
        const gripEnd = vec(...head).addScaledVector(vec(...direction),.028);
        box.expandByPoint(gripEnd).expandByScalar(.005);
      }
      const {min,max} = box;
      for (const xyz of (pressed('isolate') ? [atPosition(path, position)] : path)) {
        const offset = vec(...xyz).multiplyScalar(.001);
        for (const x of [min.x,max.x]) for (const y of [min.y,max.y]) for (const z of [min.z,max.z]) {
          const pt = vec(x,y,z).add(offset);
          bounds.expandByPoint(vec(pt.dot(right), pt.dot(up), pt.dot(direction)));
        }
      }
    }
    const center = bounds.getCenter(vec());
    // Focus preserves the orbit and surrounding context. Isolation fills
    // the workspace with just the selected piece at its current position.
    extent = bounds.getSize(vec()).multiplyScalar(focus && !pressed('isolate') ? 1.85 : 1).toArray();
    controls.target.copy(right).multiplyScalar(center.x).addScaledVector(up, center.y).addScaledVector(direction, center.z);
    // A tiny tilt fixes the azimuth for the pole of the Z-up orbit.
    if (view === 'top') direction.x = .00001;
    camera.position.copy(controls.target).addScaledVector(direction, 2);
    camera.zoom = 1;
    resize();
    controls.update();
    loop.request();
  }

  function makeTags() {
    const overlay = $('callouts');
    overlay.replaceChildren();
    tags = [];
    if (!pressed('labels')) return;
    const used = new Set();
    for (const mesh of selected ? [selected] : items) {
      const {p, active} = mesh.userData;
      if (!selected && (!active || (p.role === 'screw' && (step.phase === 'frame' || used.has(p.group))))) continue;
      if (tags.length >= (step.phase === 'frame' ? 6 : 12)) break;
      used.add(p.group);
      const tag = document.createElement('span');
      tag.className = 'tag';
      const {tag:partTag,sign} = names.get(p);
      let title = partTag;
      if (step.id === 'torso-overview' && sign) {
        const name = p.group.split('_')[0];
        title = name[0].toUpperCase() + name.slice(1) + ' ' + partTag;
      }
      if (!selected && p.role === 'screw' && !step.single) {
        const count = items.filter(m=>m.userData.p.group === p.group).length;
        title = count + ' × ' + p.label.split(' · ').at(-1);
      }
      tag.textContent = title;
      tag.dataset.long = title;
      tag.dataset.short = title.replace('Open left shin','Shin').replace('Left thigh','Thigh')
        .replace('Ankle pitch','Ankle').replace('Side plate','Cheek')
        .replace(/^(Left|Right|Neck) ([+−] .+)$/,(_,side,part)=>side[0] + ' ' + part)
        .replace(/(upper|lower|front|rear|left|right) · M[23] × [0-9]+$/, '$1');
      const line = document.createElement('span');
      line.className = 'leader';
      overlay.append(line, tag);
      tags.push({mesh,tag,line});
    }
  }

  function layoutTags() {
    const sides = [[],[]];
    for (const entry of tags) {
      const {mesh,tag,line} = entry;
      const label = width < 520 ? tag.dataset.short : tag.dataset.long;
      if (tag.textContent !== label) tag.textContent = label;
      const pos = mesh.userData.center.clone().add(mesh.position).project(camera);
      const hide = Math.abs(pos.x)>1 || Math.abs(pos.y)>1;
      tag.hidden = line.hidden = hide;
      if (hide) continue;
      entry.x = (1 + pos.x) * width / 2;
      entry.y = (1 - pos.y) * height / 2;
      sides[+(pos.x>0)].push(entry);
    }
    for (const [side,list] of sides.entries()) {
      list.sort((a,b)=>a.y-b.y);
      // Reserve the upper-left corner for the robot orientation compass.
      let min = side === 0 ? (width < 520 ? 74 : 96) : 17;
      min = Math.max(12,Math.min(min,height - 15 - (list.length-1)*22));
      const gap = Math.min(width < 520 ? 25 : 32,(height-min-15)/Math.max(1,list.length-1));
      list.forEach(({tag,line,x,y}, i) => {
        const tx = side ? width - 9 - tag.offsetWidth : 9;
        const ty = Math.max(min, Math.min(y, height - 17 - (list.length-i-1)*gap));
        min = ty + gap;
        tag.style.transform = 'translate(' + tx + 'px,' + (ty-tag.offsetHeight/2) + 'px)';
        const dx = (side ? tx : tx + tag.offsetWidth) - x, dy = ty-y;
        line.style.width = Math.hypot(dx, dy) + 'px';
        line.style.transform = 'translate(' + x + 'px,' + y + 'px) rotate(' + Math.atan2(dy,dx) + 'rad)';
      });
    }
  }

  function appearance() {
    placeDriver();
    routes.update(pressed('isolate') || position < 0.999);
    $('driver').disabled = pressed('isolate') || !!step.single;
    for (const stop of stops.children) stop.disabled = pressed('isolate');
    trails.visible = !pressed('isolate') && !selected;
    for (const mesh of items) {
      const {p,active} = mesh.userData;
      mesh.visible = !pressed('isolate') || mesh === selected;
      const highlight = selected ? mesh === selected : active;
      let key = p.role;
      if (selected === mesh) key = 'selected';
      else if (!highlight && pressed('xray')) key = 'ghost';
      else if (active && !selected && (!step.overview || p.role === 'print') &&
        !(step.phase === 'frame' && p.role === 'screw')) key = 'active';
      mesh.material = materials[key];
      const showEdges = mesh.visible && key !== 'ghost' && p.role !== 'screw' && (highlight || step.phase !== 'frame');
      if (showEdges && !mesh.children.length) {
        mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(mesh.geometry, 37), outlines));
      }
      if (mesh.children.length) mesh.children[0].visible = showEdges;
    }
    $('key-label').textContent = selected ? 'Selected' : !step.active.length ? 'Tap a part' : step.overview && step.active.length === step.visible.length ? 'Prints' : 'This step';
    $('isolate').disabled = !selected;
    makeTags();
    loop.request();
  }

  // Keep the original mesh index as the value, even when a native select
  // only has a few matching options. Mobile pickers may ignore hidden rows.
  function filterParts() {
    const query = $('part-search').value.trim().toLowerCase().split(/\s+/);
    const options = [];
    items.forEach(({userData:{p,active}},i)=>{
      const label = names.get(p).label;
      if (query.every(word=>label.toLowerCase().includes(word))) {
        options.push(new Option((active?'◆ ':'')+label,String(i)));
      }
    });
    const prompt = options.length ? 'Inspect a part · '+options.length+' shown' : 'No matches';
    $('part').replaceChildren(new Option(prompt,''),...options);
    $('part').disabled=!options.length;
  }
  $('part-search').oninput = ()=>{filterParts();pick(null);};
  function pick(mesh) {
    selected = mesh;
    const focused = $('camera').value === 'focus';
    if (focused && !selected) $('camera').value = 'guide';
    focusOption.disabled = !selected;
    const value = mesh ? String(items.indexOf(mesh)) : '';
    $('part').value = value;
    if (mesh && $('part').value !== value) {
      $('part-search').value='';
      filterParts();
      $('part').value=value;
    }
    const isolated = pressed('isolate');
    if (!selected) toggle('isolate',false);
    if (!selected) $('position').disabled = $('play').disabled = false;
    appearance();
    if (isolated || focused) fit();
  }

  function move(value) {
    position = THREE.MathUtils.clamp(value, 0, 1);
    $('position').value = Math.round(position*100);
    routes.update(pressed('isolate') || position < 0.999);
    if (sockets.length) {
      for (const [i,stop] of [...stops.children].entries()) {
        if (Math.abs(position-i/3) < .005) stop.setAttribute('aria-current','step');
        else stop.removeAttribute('aria-current');
      }
    }
    for (const mesh of items) {
      if (mesh.userData.active) mesh.position.fromArray(atPosition(mesh.userData.path,position)).multiplyScalar(.001);
    }
    placeDriver();
    loop.request();
  }

  function play(on) {
    playing = on;
    $('play').textContent = on ? 'Pause' : step.overview || step.phase === 'frame'
      ? (position < 1 ? 'Collapse' : 'Explode') : step.reverse ? 'Remove' : 'Play step';
    loop.request();
  }

  $('play').onclick = () => {
    if (step.phase === 'frame' || step.overview) {
      move(position < 1 ? 1 : 0);
      play(false);
      return;
    }
    if (!playing && position === (step.reverse ? 0 : 1)) move(step.reverse ? 1 : 0);
    play(!playing);
  };
  $('position').oninput = e => { move(+e.target.value / 100); play(false); };
  $('driver').onchange = () => { placeDriver(); loop.request(); };
  $('part').onchange = e => pick(items[e.target.value]);
  $('isolate').onclick = () => {
    toggle('isolate');
    play(false);
    $('position').disabled = $('play').disabled = pressed('isolate');
    appearance();
    fit();
  };
  $('xray').onclick = () => { toggle('xray'); appearance(); };
  $('labels').onclick = () => { toggle('labels'); resize(); appearance(); };
  $('camera').onchange = fit;
  $('reset').onclick = () => { $('camera').value = 'guide'; fit(); };
  $('expand').onclick = () => {
    const expanded = $('studio').classList.toggle('expanded');
    const label = expanded ? 'Exit expanded view' : 'Expand 3D view';
    $('expand').setAttribute('aria-label', label);
    $('expand').title = label;
    $('instructions').inert = document.querySelector('header').inert = $('phases').inert = $('footnote').inert = expanded;
  };
  document.addEventListener('keydown', e => {
    if (e.key === 'Escape' && $('studio').classList.contains('expanded')) $('expand').click();
  });
  canvas.onkeydown = e => {
    const delta = Math.PI / 16;
    switch(e.key) {
      case 'ArrowRight': controls.rotateLeft(-delta); break;
      case 'ArrowLeft': controls.rotateLeft(delta); break;
      case 'ArrowUp': controls.rotateUp(delta); break;
      case 'ArrowDown': controls.rotateUp(-delta); break;
      case '+': case '=': camera.zoom = Math.min(controls.maxZoom,camera.zoom * 1.2); break;
      case '-': camera.zoom = Math.max(controls.minZoom,camera.zoom / 1.2); break;
      default: return;
    }
    e.preventDefault();
    camera.updateProjectionMatrix();
    controls.update();
    loop.request();
  };
  let down;
  canvas.addEventListener('pointerdown', e => { down = e.isPrimary ? e : null; });
  canvas.addEventListener('pointerup', e => {
    if (!down || Math.hypot(e.clientX-down.clientX,e.clientY-down.clientY)>5) return;
    const bounds = canvas.getBoundingClientRect();
    const ray = new THREE.Raycaster();
    ray.setFromCamera({x:(e.clientX-bounds.left)*2/width-1, y:1-(e.clientY-bounds.top)*2/height},camera);
    const hits = ray.intersectObjects(items.filter(m=>m.visible),false);
    const hit = hits.find(h=>h.object.material !== materials.ghost) ?? hits[0];
    pick(hit?.object);
  });

  return function show(next) {
    const sameGroup = next.single && step?.single?.group === next.single.group &&
      step.id === next.id && !pressed('isolate') && $('camera').value !== 'focus';
    step = next;
    routes.show(step);
    scene.remove(...items);
    framing = sceneParts(data.parts,step).map(description=>{
      const mesh = meshFor(description.p);
      mesh.position.set(0,0,0);
      Object.assign(mesh.userData,description);
      return mesh;
    });
    items = framing.filter(m=>m.userData.shown);
    items.sort((a,b)=>Number(b.userData.active)-Number(a.userData.active));
    scene.add(...items);
    tracePaths();
    sockets = items.filter(m => m.userData.path.length > 2 && m.userData.p.role === 'screw');
    $('motion').hidden = !!step.still;
    $('driver-select').hidden = stops.hidden = !sockets.length;
    $('driver').value = String(step.single?.index ?? 0);
    if (!sameGroup) toggle('xray',!!step.xray || sockets.length > 0);
    $('part-search').value='';
    $('part-search').hidden=items.length<24;
    filterParts();
    if (!sameGroup) $('camera').value = 'guide';
    toggle('isolate',false);
    $('position').disabled = $('play').disabled = false;
    $('play').title = step.overview || step.phase === 'frame' ? 'Toggle illustrative separation' : 'Animate the current step';
    $('from').textContent = step.overview || step.phase === 'frame' ? 'Illustrative layout' : step.reverse ? 'Removed' : 'Separated';
    $('to').textContent = step.overview || step.phase === 'frame' ? 'Together' : 'Seated';
    move(step.still ? 1 : 1-step.start);
    play(false);
    pick(null);
    if (!sameGroup) fit();
    $('loading').hidden = true;
  };
}
