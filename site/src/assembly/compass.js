// Project the actual world axes onto the orthographic workbench. Front,
// robot-left and up are +X, +Y and +Z. Near-axial arrows become dots or
// crosses so there is still a depth cue in a preset face-on view.
export function createCompass(stage) {
  const el = document.createElement('canvas');
  el.className = 'compass';
  el.width = 300;
  el.height = 234;
  el.setAttribute('role','img');
  el.setAttribute('aria-label','Robot orientation. F for front, L for robot left, U for up.');
  const ctx = el.getContext('2d');
  if (!ctx) return () => {};
  stage.append(el);
  ctx.scale(3,3);
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.lineCap = 'round';
  const axes = [['Front','#ffbe73'], ['Left','#78dec6'], ['Up','#96cbff']];
  let previous;
  return camera => {
    const matrix = camera.matrixWorldInverse.elements;
    const compact = el.clientWidth < 90;
    const key = [compact,...matrix.slice(0,11)].join();
    if (previous === key) return;
    previous = key;
    ctx.clearRect(0,0,100,78);
    const labels = [];
    for (const [i,[name,color]] of axes.entries()) {
      const x = matrix[i*4], y = -matrix[i*4+1];
      const length = Math.hypot(x,y);
      ctx.fillStyle = ctx.strokeStyle = color;
      ctx.lineWidth = 1.5;
      const a = 50 + x*21, b = 39 + y*21;
      if (length < .18) {
        ctx.beginPath();
        ctx.arc(50,39,4.4,0,Math.PI*2);
        ctx.stroke();
        if (matrix[i*4+2] < 0) {
          ctx.beginPath();
          ctx.moveTo(48,37); ctx.lineTo(52,41);
          ctx.moveTo(48,41); ctx.lineTo(52,37);
          ctx.stroke();
        } else ctx.fillRect(49,38,2,2);
      } else {
        ctx.beginPath();
        ctx.moveTo(50,39); ctx.lineTo(a,b);
        ctx.stroke();
        const angle = Math.atan2(y,x);
        ctx.beginPath();
        ctx.moveTo(a,b);
        for (const t of [angle-.48,angle+.48]) ctx.lineTo(a-5*Math.cos(t),b-5*Math.sin(t));
        ctx.fill();
      }
      const dx = length < .18 ? 12 : 32*x;
      const dy = length < .18 ? 11 : 30*y;
      labels.push({name,color,dx,dy});
    }
    const placed = [];
    for (const {name,color,dx,dy} of labels) {
      const text = compact ? name[0] : name;
      ctx.font = compact ? 'bold 14px system-ui' : '600 11px system-ui';
      let ty = dy;
      const overlaps = y=>placed.some(([x0,y0]) =>
        Math.abs(x0-dx)<(compact ? 12 : 28) && Math.abs(y0-y)<13);
      for (const shift of [0,-14,14,-28,28]) {
        if (Math.abs(dy+shift)<=31 && !overlaps(dy+shift)) { ty = dy+shift; break; }
      }
      placed.push([dx,ty]);
      ctx.strokeStyle = '#0e1622';
      ctx.lineWidth = 3;
      ctx.strokeText(text,50+dx,39+ty);
      ctx.fillStyle = color;
      ctx.fillText(text,50+dx,39+ty);
    }
  };
}
