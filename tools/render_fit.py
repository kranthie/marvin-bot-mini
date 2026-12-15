"""Explode the unpowered fit pieces along each servo's actual drive axis.

Run MUJOCO_GL=egl python tools/render_fit.py --out docs/media/fit-kit.png
with the cad and sim extras. Use --knee or --torso for the assembly sequences.
Colours identify each part's role.
"""

import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageColor, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from cad import layout, sts, torso_fit  # noqa: E402
from cad.build import all_parts  # noqa: E402
from cad.fit_kit import build_host, to_host, variants  # noqa: E402
from cad.lib import span, transform, union  # noqa: E402

WIDTH, HEIGHT = 1190, 1180
INK = "#173247"
COLORS = ("#50677b", "#5db2cb", "#f48632")
HOSTS = ("left_thigh", "left_shin")


def geometry():
    """Yield unmodified split prints and the same unplugged servos as drive_sweep."""
    for host, mounts, followers in variants(all_parts()):
        if host.name not in HOSTS:
            continue
        prints, _ = build_host(host, mounts, followers)
        yield from prints.items()
        for joint in mounts:
            horns = sts.horns()
            if joint not in followers:
                horns, _ = horns.split_by_plane([0, 0, 1], -1)
            yield joint, transform(union(sts.body(), horns), to_host(host.link, joint))


def meshes():
    for name, solid in geometry():
        mesh = solid.to_mesh()
        yield name, (mesh.vert_properties[:, :3], mesh.tri_verts)


def panel(parts, host):
    thigh = host == "left_thigh"
    link = host + "_link"
    primary = "left_knee" if thigh else "left_ankle_pitch"
    names = [host, primary]
    if thigh:
        names.extend(["left_hip_yaw", "left_knee_plus", "left_knee_minus"])
    else:
        names.append("left_ankle_pitch_cheek")

    placed, lines = [], []
    for name in names:
        vertices, faces = parts[name]
        category = 0 if name == host else 2 if name.startswith(primary + "_") else 1
        if category:
            joint = primary if category == 2 else name
            axis = to_host(link, joint)[:3, 2]
            offset = axis * (126 if category == 2 else 64)
            center = (vertices.min(axis=0) + vertices.max(axis=0)) / 2
            if name.endswith("_cheek"):
                # The cheek carries the knee plate and two ankle case tabs.
                # Guide through a tab instead of ending in the open sleeve.
                for root in (np.zeros(3), to_host(link, joint)[:3] @ [8.3, 10.25, 0, 1]):
                    lines.append(np.array([root - axis * 22, root + offset + axis * 4]))
            elif thigh:
                lines.append(np.array([center, center + offset]))
            vertices = vertices + offset
        placed.append((name, vertices, faces, category))
    return render(placed, lines, WIDTH, HEIGHT, [1, 0.61, 0.55])


def render(placed, lines, width, height, eye, arrows=()):
    # A common orthographic projection keeps the exploded axes parallel.
    eye = np.array(eye, float)
    eye /= np.linalg.norm(eye)
    right = np.cross([0, 0, 1], eye)
    right /= np.linalg.norm(right)
    up = np.cross(eye, right)
    axes = np.array([right, up])
    spec = mujoco.MjSpec()
    spec.visual.global_.offwidth = width
    spec.visual.global_.offheight = height
    spec.visual.headlight.ambient = [0.50] * 3
    spec.visual.headlight.diffuse = [0.57] * 3
    spec.visual.headlight.specular = [0.08] * 3
    spec.add_texture(
        name="paper",
        type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT,
        rgb1=[1] * 3,
        rgb2=[1] * 3,
        width=8,
        height=8,
    )
    points = []
    for name, vertices, faces, category in placed:
        points.append(vertices @ axes.T)
        rgb = np.array(ImageColor.getrgb(COLORS[category])) / 255
        spec.add_mesh(name=name, uservert=vertices.ravel() / 1000, userface=faces.ravel())
        spec.worldbody.add_geom(
            type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name, rgba=[*rgb, 1], contype=0, conaffinity=0
        )
    projected = np.concatenate(points)
    center = (projected.max(axis=0) + projected.min(axis=0)) / 2
    scale = np.min(np.array([width - 124, height - 100]) / np.ptp(projected, axis=0))
    camera = spec.worldbody.add_camera(
        name="fit",
        pos=eye * 0.45 + center @ axes / 1000,
        xyaxes=axes.ravel(),
        fovy=height / scale / 1000,
    )
    if hasattr(camera, "proj"):
        camera.proj = mujoco.mjtProjection.mjPROJ_ORTHOGRAPHIC
    else:
        camera.orthographic = True
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    with mujoco.Renderer(model, height, width) as renderer:
        renderer.update_scene(data, camera="fit")
        pixels = renderer.render()
    paper = Image.new("RGB", (width, height), "white")
    guide = ImageDraw.Draw(paper)
    for line in lines:
        a, b = (line @ axes.T - center) * [scale, -scale] + [width / 2, height / 2]
        n = round(np.linalg.norm(b - a) / 20)
        for i in range(n):
            guide.line(
                [tuple(a + (b - a) * i / n), tuple(a + (b - a) * (i + 0.55) / n)], "#99afbe", 3
            )
    for start, end, color in arrows:
        a, b = (np.array([start, end]) @ axes.T - center) * [scale, -scale] + [
            width / 2,
            height / 2,
        ]
        direction = (b - a) / np.linalg.norm(b - a)
        normal = np.array([-direction[1], direction[0]])
        tip = b - 40 * direction
        guide.line((tuple(a), tuple(tip)), color, 11)
        guide.polygon([tuple(b), tuple(tip + normal * 21), tuple(tip - normal * 21)], color)
    return Image.fromarray(
        np.where((pixels.min(axis=2) < 250)[:, :, None], pixels, np.asarray(paper))
    )


def label(d, x, y, text, size, heavy=False, color=INK):
    try:
        font = ImageFont.truetype("DejaVuSans-Bold.ttf" if heavy else "DejaVuSans.ttf", size)
    except OSError:
        font = ImageFont.load_default(size)
    d.text((x, y), text, fill=color, font=font, anchor="lm")


def sheet(parts):
    page = Image.new("RGB", (2 * WIDTH, HEIGHT + 330), "white")
    d = ImageDraw.Draw(page)

    d.rectangle((0, 0, page.width, 110), fill=INK)
    label(d, 68, 55, "Left leg  /  Exploded fit study", 51, True, "white")
    label(d, 1750, 55, "UNPOWERED ONLY", 46, True, "#ffb676")
    for i, host in enumerate(HOSTS):
        x = i * WIDTH
        page.paste(panel(parts, host), (x, 215))
        label(d, x + 68, 177, ["Thigh", "Shin"][i], 48, True)
        label(
            d,
            x + 293,
            177,
            ["Hip yaw and knee  /  two knee rails", "Ankle pitch  /  removable cheek"][i],
            37,
        )
    d.line((WIDTH, 135, WIDTH, HEIGHT + 175), "#dbe4e9", 3)
    y = HEIGHT + 266
    d.line((65, y - 52, page.width - 65, y - 52), "#dbe4e9", 3)
    for x, text, color in zip(
        [68, 490, 918], ["Main print", "Servo case", "Removable print"], COLORS, strict=True
    ):
        d.rounded_rectangle((x, y - 19, x + 38, y + 19), radius=7, fill=color)
        label(d, x + 59, y, text, 38)
    label(d, 1680, y, "Screws and wiring omitted", 36, color="#536978")
    return page


def knee(parts):
    """Hold the thigh fixed and separate the shin pieces only along world Y."""
    origin = layout.ORIGIN["left_shin_link"]
    thigh = layout.ORIGIN["left_thigh_link"] - origin
    placed = []
    for name, (v, f) in parts.items():
        if name == "left_ankle_pitch_cheek":
            offset = np.array([0, 112, 0])
        elif name in ("left_shin", "left_ankle_pitch"):
            offset = np.array([0, -112, 0])
        else:
            offset = thigh
        servo = name in ("left_hip_yaw", "left_knee", "left_ankle_pitch")
        separate = name.endswith(("_plus", "_minus", "_cheek"))
        placed.append((name, v + offset, f, 1 if servo else 2 if separate else 0))

    blue, orange = "#126c8a", "#be5016"
    lines = [((0, -143, 0), (0, 137, 0)), ((0, -94, -120), (0, 131, -120))]
    arrows = [
        ((0, -104, 0), (0, -36, 0), blue),
        ((0, -81, -120), (0, -16, -120), blue),
        ((0, 106, 0), (0, 35, 0), orange),
        ((0, 106, -120), (0, 35, -120), orange),
    ]
    view = render(placed, lines, 2380, 1760, [1, 0.43, 0.28], arrows)
    page = Image.new("RGB", (view.width, view.height + 220), "white")
    page.paste(view, (0, 110))
    d = ImageDraw.Draw(page)
    d.rectangle((0, 0, page.width, 110), fill=INK)
    label(d, 68, 55, "Left knee  /  Fit order", 51, True, "white")
    label(d, 1750, 55, "UNPOWERED ONLY", 46, True, "#ffb676")
    for x, number, title, line1, line2, color in [
        (
            70,
            "1",
            "Open shin",
            "Keep the ankle servo seated.",
            "Slide from −Y onto the follower.",
            blue,
        ),
        (
            1620,
            "2",
            "Long cheek",
            "Slide from +Y onto the knee",
            "drive horn and ankle together.",
            orange,
        ),
    ]:
        d.ellipse((x, 200, x + 80, 280), fill=color)
        label(d, x + 24, 240, number, 44, True, "white")
        label(d, x + 110, 240, title, 54, True, color)
        label(d, x, 346, line1, 42)
        label(d, x, 409, line2, 42)
    y = page.height - 58
    d.line((65, y - 52, page.width - 65, y - 52), "#dbe4e9", 3)
    label(d, 68, y, "Hold the thigh fixed. Keep both knee plates on the same axis.", 39, True)
    label(d, 1680, y, "Screws and wiring omitted", 36, color="#536978")
    return page


def torso_parts():
    """Extract the actual left shoulder sleeve, seats and near screws in servo mm."""
    host, mounts, followers = next(r for r in variants(all_parts()) if r[0].name == "torso")
    parts, _ = build_host(host, mounts, followers)
    matrices = {j: to_host(host.link, j) for j in mounts}
    joint = "left_shoulder_pitch"
    local = np.linalg.inv(matrices[joint])
    sleeve = transform(parts["torso"], local) ^ span((-15, 39.4), (-14.96, 14.96), (-35, 5))
    seats = [transform(parts[k], local) for k in torso_fit.seat_names(joint)]
    screws = [
        transform(item.solid, local)
        for item, j, stage, *_ in torso_fit._screws(host, matrices)
        if j == joint and stage == "bench"
    ]
    drive, _ = sts.horns().split_by_plane([0, 0, 1], -1)
    return sleeve, union(sts.body(), drive), seats, screws


def torso_sheet(sleeve, case, seats, screws):
    """Show the bench operation and slide the same pieces into the open sleeve."""
    # Expose the two occupied holes in the otherwise solid case model.
    case = case - union(*screws)
    page = Image.new("RGB", (2 * WIDTH, HEIGHT + 390), "white")
    d = ImageDraw.Draw(page)
    d.rectangle((0, 0, page.width, 110), fill=INK)
    label(d, 68, 55, "Torso  /  Left shoulder pitch", 51, True, "white")
    label(d, 1750, 55, "UNPOWERED ONLY", 46, True, "#ffb676")
    basis = layout.SERVOS["left_shoulder_pitch"].M[:3, :3]

    def point(x, y, z):
        return basis @ [x, y, z]

    def mesh(name, part, offset, role):
        m = part.to_mesh()
        v = m.vert_properties[:, :3] @ basis.T + point(0, 0, offset)
        return name, v, m.tri_verts, role

    for i, (title, detail, eye) in enumerate(
        [
            (
                "1   Fit both seats on the bench",
                "Use the rear holes closest to the shaft.",
                [1, -0.65, 0.43],
            ),
            (
                "2   Insert the case and seats together",
                "Slide along the shaft. Leave the outer rails off.",
                [1, 0.60, 0.48],
            ),
        ]
    ):
        offset = 86 if i else 0
        placed = [mesh("case", case, offset, 1)]
        lines, arrows = [], []
        for k, (seat, screw) in enumerate(zip(seats, screws, strict=True)):
            placed.append(mesh(f"seat{k}", seat, offset if i else -24, 2))
            placed.append(mesh(f"screw{k}", screw, offset if i else -48, 0))
            x, y = sts.BOTTOM_HOLES[k]
            lines.append([point(x, y, -32 if i else -82), point(x, y, 56 if i else -30)])
        if i:
            placed.append(mesh("sleeve", sleeve, 0, 0))
            arrows.append((point(19, 0, 42), point(19, 0, 16), "#126c8a"))
        left = i * WIDTH
        page.paste(render(placed, lines, WIDTH, HEIGHT, eye, arrows), (left, 265))
        label(d, left + 64, 177, title, 46, True)
        label(d, left + 64, 238, detail, 40)
    d.line((WIDTH, 135, WIDTH, HEIGHT + 255), "#dbe4e9", 3)
    y = page.height - 62
    d.line((65, y - 56, page.width - 65, y - 56), "#dbe4e9", 3)
    for x, name, color in zip(
        [68, 490, 880], ["M2 × 5 screws", "Servo case", "Rear seats"], COLORS, strict=True
    ):
        d.rounded_rectangle((x, y - 19, x + 38, y + 19), radius=7, fill=color)
        label(d, x + 59, y, name, 38)
    label(d, 1500, y, "Sleeve cutaway  /  wiring omitted", 37, color="#536978")
    return page


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--knee", action="store_true", help="show the two-step knee fit")
    mode.add_argument("--torso", action="store_true", help="show the torso seat sequence")
    ap.add_argument("--out", type=Path)
    args = ap.parse_args()
    name = "torso-fit" if args.torso else "knee-fit" if args.knee else "fit-kit"
    path = args.out or ROOT / "outputs/renders" / f"{name}.png"
    path.parent.mkdir(parents=True, exist_ok=True)
    if args.torso:
        torso_sheet(*torso_parts()).save(path)
    else:
        image = knee if args.knee else sheet
        image(dict(meshes())).save(path)


if __name__ == "__main__":
    main()
