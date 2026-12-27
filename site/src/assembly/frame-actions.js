// Inspection cameras and access conditions, one per instruction in frame.js.
// Routes are the fitted zero-pose reference. Loose subassemblies have no leads.
const hips = /hip|waist|IMU/i, legs = /ankle|knee/i;
const yoke = /shoulder roll → .*shoulder yaw/i, ribbon = /camera ribbon/i;
const torso = /waist yaw|pack lead|IMU|boost|USB|e-stop/i;
const grip = /gripper/i;
const paired = (n)=>['left','right'].map(side=>'frame-'+n+'-'+side);
const views = [
  [
    ['IMU pocket',[-1,.55,1.25],{routes:/IMU/i,showRoutes:true,omit:/waist yaw/i}],
    ['Sleeve walls',[.5,1,.32],{routes:hips}],
  ],
  [
    ['Drive and follower plates',[1,.6,.35],{routes:hips}],
    ['Empty hip brackets',[-1,-.65,.4],{visible:paired(2),focus:paired(2),omit:/hip pitch/i}],
  ],
  [
    ['Yaw attachment',[.3,1,-1.1],{visible:paired(3)}],
    ['Pitch attachment',[-1,.75,.35],{routes:hips}],
  ],
  [
    ['Two cases in the thigh',[.82,1,.22],{routes:/hip yaw → .*knee/i}],
    ['Closed knee sleeve',[-.3,1,-.25],{visible:paired(4),start:1}],
  ],
  [
    ['Ankle opening',[-.7,1,.4],{visible:paired(5)}],
    ['Knee follower plate',[.75,-1,.32],{routes:legs}],
  ],
  [
    ['Roll horns',[1,1,-.5],{visible:paired(6)}],
    ['Pitch plates',[-.5,1,.5],{routes:legs}],
  ],
  [
    ['Toe and heel hardware',[-1,.72,-.5],{start:1}],
    ['Key entry with the shin off',[-.32,.24,1],{visible:[...paired(6),...paired(7)],omit:/ankle pitch|foot sole/i}],
  ],
  [
    ['Three servo mounts',[.5,1,1],{routes:/shoulder pitch|neck yaw/i}],
    ['Rear service window',[-1,.38,.2],{start:1}],
    ['Waist and cable space',[-1,-.5,-.62],{routes:/waist yaw/i,showRoutes:true}],
    ['Computer and pack',[1,.6,.41],{routes:torso}],
  ],
  [
    ['Before the roll case',[.6,1,.64],{omit:/shoulder roll ·|case\) · .*shoulder roll/i}],
    ['Side access',[-.7,1,.4],{omit:/shoulder roll/i}],
  ],
  [
    ['Yaw plate and upper arm',[1,.68,-.77],{visible:[...paired(10),...paired(11)],focus:['frame-10-left','frame-11-left'],omit:/shoulder roll/i}],
    ['Lead behind the yoke',[-1,.25,.13],{routes:yoke,showRoutes:true,xray:true,visible:[...paired(9),...paired(10),...paired(11)]}],
  ],
  [
    ['Yaw screw line',[.68,1,.4],{routes:/shoulder yaw/i}],
    ['Access without the elbow',[-.6,-1,.37],{visible:paired(11),omit:/elbow/i}],
  ],
  [
    ['Wrist and palm',[1,.75,-.55],{visible:[...paired(12),...paired(13)]}],
    ['Elbow plates',[-.72,1,.38],{routes:/elbow|gripper/i,showRoutes:true}],
  ],
  [
    ['Wrist plate',[.68,1,-.73],{omit:/gripper|jaw/i}],
    ['Grip faces',[1,-.46,.3],{routes:grip}],
  ],
  [
    ['Neck yaw screws',[.75,.67,-1],{visible:['frame-14']}],
    ['Ribbon passage',[-.75,1,.68],{routes:ribbon,showRoutes:true}],
  ],
  [
    ['Pitch case and lens',[1,-.8,.37]],
    ['Camera ribbon',[-1,.68,.4],{routes:ribbon,showRoutes:true}],
  ],
  [
    ['Leg covers',[.85,1,.1],{start:1}],
    ['Cuffs and cable gap',[1,-.7,.13],{routes:/wrist yaw|gripper/i,showRoutes:true}],
  ],
  [
    ['Cover hooks',[1,.6,-.7],{start:1}],
    ['Rear eye bolt holes',[-1,-.35,.2],{routes:torso}],
  ],
  [
    ['Visor and ear inserts',[1,.85,.3],{start:1}],
    ['Lens and ribbon',[-.5,.93,-.23],{routes:ribbon,showRoutes:true}],
  ],
];

export function frameActions(step) {
  const specs = views[Number(step.id.slice(6))-1];
  if (specs?.length !== step.actions.length) throw Error('Missing view for '+step.id);
  return specs.map(([title,eye,changes],i)=>({
    id:step.id+'-'+(i+1), title, text:step.actions[i], hardware:step.hardware,
    scene:{...step,eye,...changes},
  }));
}
