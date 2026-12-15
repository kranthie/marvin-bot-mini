// Embedded in each report. A small orthographic depth buffer lets the same CAD
// meshes work from a local file even when a browser has no WebGL context.
function createPoseRenderer(canvas, model, frames, view) {
  const context = canvas.getContext("2d");
  const poses = [frames.reference_body_cm, frames.actual_body_cm];
  const rotations = [frames.reference_body_xyzw, frames.actual_body_xyzw];
  const [x, y, z, w] = rotations[0][0][0];
  const heading = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  const elevation = (7 * Math.PI) / 180;
  let angle = Number(view.value),
    frame = 0,
    image,
    pixels,
    depth;

  function decode(encoded, Type) {
    const bytes = Uint8Array.from(atob(encoded), (c) => c.charCodeAt(0));
    return new Type(bytes.buffer);
  }

  const parts = model.parts.map((part) => {
    const vertices = decode(part.xyz, Int16Array);
    return {
      link: part.link,
      material: part.material,
      vertices,
      faces: decode(part.faces, Uint16Array),
      screen: new Float32Array(vertices.length),
    };
  });

  // Keep the scale fixed through a crouch and use the same floor in both views.
  // The horizontal camera follows each pelvis, as the robot can walk several metres.
  function fitView() {
    const theta = heading + (angle * Math.PI) / 180;
    const cos = Math.cos(theta),
      sin = Math.sin(theta);
    const up = Math.sin(elevation),
      forward = Math.cos(elevation);
    const camera = [
      [-sin, cos, 0],
      [up * cos, up * sin, -forward],
      [forward * cos, forward * sin, up],
    ];
    let left = 0,
      right = 0,
      top = 62;
    for (const clip of poses) {
      for (const pose of clip) {
        for (const [px, py, pz] of pose) {
          const dx = px - pose[0][0],
            dy = py - pose[0][1];
          const horizontal = cos * dy - sin * dx;
          left = Math.min(left, horizontal);
          right = Math.max(right, horizontal);
          top = Math.max(top, pz * forward - up * (cos * dx + sin * dy) + 7);
        }
      }
    }
    return { camera, top, width: right - left + 14, offset: (left + right) / 2 };
  }
  let fit = fitView();

  function resize() {
    if (!canvas.clientWidth) return;
    const width = 2 * canvas.clientWidth;
    const height = 2 * canvas.clientHeight;
    if (image && canvas.width === width && canvas.height === height) return;
    canvas.width = width;
    canvas.height = height;
    image = context.createImageData(width, height);
    pixels = new Uint32Array(image.data.buffer);
    depth = new Float32Array(width * height);
  }

  // Rows of the link-to-screen transform. Quaternions are world-space xyzw,
  // so adjacent parts can be drawn directly without integrating joint angles.
  function project(part, position, q, camera, centerX, floor, scale, pelvis) {
    const [x, y, z, w] = q;
    const link = [
      [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ];
    const delta = [position[0] - pelvis[0], position[1] - pelvis[1], position[2]];
    const { vertices, screen } = part;
    for (let axis = 0; axis < 3; axis++) {
      const [a, b, c] = camera[axis];
      const base = axis === 0 ? centerX : axis === 1 ? floor : 0;
      const origin = base + scale * (a * delta[0] + b * delta[1] + c * delta[2]);
      // Packed vertices are tenths of a millimetre; clip positions are centimetres.
      const factor = scale / 100;
      const dx = factor * (a * link[0][0] + b * link[1][0] + c * link[2][0]);
      const dy = factor * (a * link[0][1] + b * link[1][1] + c * link[2][1]);
      const dz = factor * (a * link[0][2] + b * link[1][2] + c * link[2][2]);
      for (let i = 0; i < vertices.length; i += 3) {
        screen[i + axis] = origin + dx * vertices[i] + dy * vertices[i + 1] + dz * vertices[i + 2];
      }
    }
  }

  function finish(material, target) {
    if (material === "petg") return target ? [110, 211, 194] : [237, 239, 241];
    if (material === "pa_cf") return target ? [46, 108, 108] : [108, 120, 135];
    if (material === "tpu" || material === "petg_black") return [30, 38, 47];
    return [59, 70, 83];
  }

  // Rasterize the visible faces using barycentric edge tests. Evaluate the plane
  // depth at each pixel so hands, forearms and shells occlude one another correctly.
  function paint(part, target) {
    const { faces, screen: v } = part;
    const [red, green, blue] = finish(part.material, target);
    const width = canvas.width,
      height = canvas.height;
    for (let i = 0; i < faces.length; i += 3) {
      const a = 3 * faces[i],
        b = 3 * faces[i + 1],
        c = 3 * faces[i + 2];
      const ax = v[a],
        ay = v[a + 1],
        az = v[a + 2];
      const bx = v[b] - ax,
        by = v[b + 1] - ay,
        bz = v[b + 2] - az;
      const cx = v[c] - ax,
        cy = v[c + 1] - ay,
        cz = v[c + 2] - az;
      // Positive projected area for front faces in a downwards screen Y axis.
      const area = by * cx - bx * cy;
      if (area <= 0) continue;
      const x0 = Math.max(0, Math.ceil(ax + Math.min(0, bx, cx)));
      const x1 = Math.min(width - 1, Math.floor(ax + Math.max(0, bx, cx)));
      const y0 = Math.max(0, Math.ceil(ay + Math.min(0, by, cy)));
      const y1 = Math.min(height - 1, Math.floor(ay + Math.max(0, by, cy)));
      if (x1 < x0 || y1 < y0) continue;
      const nx = bz * cy - by * cz,
        ny = bx * cz - bz * cx;
      const normalLength = Math.sqrt(nx * nx + ny * ny + area * area);
      const light = (-0.42 * nx - 0.76 * ny + 0.5 * area) / normalLength;
      const shade = 0.6 + 0.47 * Math.max(0, light) - (0.12 * ny) / normalLength;
      const color =
        Math.min(255, shade * red) |
        0 |
        ((Math.min(255, shade * green) | 0) << 8) |
        ((Math.min(255, shade * blue) | 0) << 16) |
        0xff000000;
      for (let py = y0; py <= y1; py++) {
        let u = (py - ay) * cx - (x0 - ax) * cy;
        let t = (x0 - ax) * by - (py - ay) * bx;
        let index = py * width + x0;
        for (let px = x0; px <= x1; px++, index++, u -= cy, t += by) {
          if (u < 0 || t < 0 || u + t > area) continue;
          const z = az + (bz * u + cz * t) / area;
          if (z > depth[index]) {
            depth[index] = z;
            pixels[index] = color;
          }
        }
      }
    }
  }

  function draw(index) {
    frame = index;
    resize();
    if (!image) return;
    const { camera, top, width, offset } = fit;
    const scale = Math.min(canvas.width / (2 * width), canvas.height / (top + 8));
    const floor = (canvas.height + (top - 2) * scale) / 2;
    depth.fill(-Infinity);
    pixels.fill(0);
    for (let side = 0; side < 2; side++) {
      const pose = poses[side][frame];
      const center = canvas.width * (side ? 0.75 : 0.25) - offset * scale;
      for (const part of parts) {
        project(
          part,
          pose[part.link],
          rotations[side][frame][part.link],
          camera,
          center,
          floor,
          scale,
          pose[0],
        );
        paint(part, side === 0);
      }
    }
    context.putImageData(image, 0, 0);
    context.save();
    context.globalCompositeOperation = "destination-over";
    for (const fraction of [0.25, 0.75]) {
      context.save();
      context.translate(canvas.width * fraction - offset * scale, floor);
      context.scale(20 * scale, 3.5 * scale);
      const shadow = context.createRadialGradient(0, 0, 0, 0, 0, 1);
      shadow.addColorStop(0, "rgba(30, 57, 69, 0.25)");
      shadow.addColorStop(1, "rgba(30, 57, 69, 0)");
      context.fillStyle = shadow;
      context.fillRect(-1, -1, 2, 2);
      context.restore();
    }
    context.restore();
  }

  let drag;
  canvas.onpointerdown = (event) => {
    canvas.setPointerCapture(event.pointerId);
    drag = { x: event.clientX, angle };
  };
  canvas.onpointermove = (event) => {
    if (!drag) return;
    angle = drag.angle + ((drag.x - event.clientX) * 360) / canvas.clientWidth;
    view.value = "custom";
    fit = fitView();
    draw(frame);
  };
  canvas.onlostpointercapture = () => {
    drag = null;
  };
  new ResizeObserver(() => {
    if (canvas.clientWidth) draw(frame);
  }).observe(canvas);
  return {
    draw,
    setAngle(value) {
      angle = value;
      fit = fitView();
    },
  };
}
