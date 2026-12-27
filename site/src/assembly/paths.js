// Offsets in CAD millimetres. A multi-leg path visits each corner in order,
// including the short final turn into a screw hole. Never cut across a bend.
export function pathFor(step, part) {
  const rest = [0, 0, 0];
  if (!step.active.includes(part.group)) return [rest];
  const offset = step.moves?.[part.group] ?? part.offset;
  return [...(Array.isArray(offset[0]) ? offset : [offset]), rest];
}

export function atPosition(path, t) {
  if (path.length === 1 || t >= 1) return path.at(-1);
  const leg = Math.max(0, t) * (path.length - 1);
  const n = Math.floor(leg);
  return path[n].map((a, i) => a + (path[n + 1][i] - a) * (leg - n));
}

// The last offset points from the seated head towards the driver. Find the
// centre of the outer head face as in cad.tool_access_audit.shaft(). The
// screw is axis-aligned and its bounding box is stored in metres.
export function driverMount(part, path) {
  const offset = path.at(-2);
  const direction = offset.map(Math.sign);
  const head = part.lo.map((v,i) => v + part.span[i] * (1 + direction[i]) / 2);
  return {direction, head};
}
