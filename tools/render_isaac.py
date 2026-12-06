"""Path-traced renders of the robot in NVIDIA Isaac Sim: the docs' animations and README still.

Draws scene files (sim/mujoco/scene.py: the robot's geometry and its bodies' poses frame by frame,
optionally a reference motion as a ghost) on a plain studio sweep with a key, a fill and a rim
light, path traced and denoised, and writes an animated WebP or a PNG. The ghost is a
translucent magenta. The camera follows the pelvis; the floor has faint 10 cm squares, so a walk
shows how far it goes, and curves up into a plain wall beyond the furthest the robot gets.

Scene files come from this repo's environment:
  python sim/motion/render_tracking.py scene <motions.npz> <dir>      the skills, with the ghost
  python tools/render_robot.py --scene <dir>                          the stance and torque cases
  python sim/mujoco/check_policy.py <policy dir> --covers --scene <file.npz>   a walking policy

Usage (in the Isaac Lab environment of sim/isaaclab/README.md, with an NVIDIA RTX GPU; set
OMNI_KIT_ACCEPT_EULA=YES only if you have read and accept NVIDIA's Isaac Sim licence):
  python tools/render_isaac.py walk.npz docs/media/skills/walk.webp
  python tools/render_isaac.py bare.npz covers.npz docs/media/robot.png --frame 0 --size 720x720
  python tools/render_isaac.py squat.npz docs/media/squat.webp --size 360x360

Isaac Sim is NVIDIA software under its own licence, not open source. Without it, the MuJoCo
renders draw the same scenes (sim/motion/render_tracking.py render, tools/render_robot.py).
"""

from __future__ import annotations

import argparse
import math
import tempfile
from pathlib import Path

import numpy as np

# tuned looks for the model's colours (sim/mujoco/model.py): linear base colour and roughness
LOOK = {
    "e5e8ea": ((0.80, 0.81, 0.82), 0.38),  # shells and printed parts
    "141416": ((0.020, 0.020, 0.022), 0.30),  # servos
    "212326": ((0.035, 0.038, 0.045), 0.45),
    "4c4f54": ((0.030, 0.031, 0.034), 0.32),
    "212123": ((0.016, 0.016, 0.017), 0.35),  # boards and the pack
    "19191c": ((0.010, 0.010, 0.012), 0.40),
    "30333a": ((0.030, 0.034, 0.040), 0.45),
}
BACKDROP = (0.30, 0.32, 0.36)
CHECKER = 0.1  # m, the floor's squares, a tenth darker than the backdrop: the robot's travel shows
GHOST = "0.85,0.06,0.45"  # magenta: it stands apart from the grey-blue backdrop
# key, fill and rim: (right, away from the camera, height) from the aim point in metres, size,
# intensity as a fraction of the key's, colour
LIGHTS = (
    ("key", (2.6, -2.2, 3.2), 2.5, 1.0, (1.0, 0.96, 0.92)),
    ("fill", (-3.0, -1.6, 1.6), 3.0, 0.25, (0.85, 0.9, 1.0)),
    ("rim", (-1.0, 2.0, 2.8), 1.5, 0.9, (0.9, 0.95, 1.0)),
)
KEY = 8000.0


def srgb_to_linear(c):
    c = np.asarray(c, float)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def wall() -> tuple[np.ndarray, np.ndarray]:
    """The backdrop past the floor: a curve up from y = 0 into a sloping wall, 60 m wide, as
    vertices (x across, y away from the camera, z up) and triangles."""
    u, a = np.meshgrid(np.linspace(-30, 30, 121), np.linspace(0, 12, 121), indexing="ij")
    z = np.where(a < 1.0, a * a / 1.6, 1 / 1.6 + (a - 1.0) * 1.25)
    v = np.stack([u, a, z], -1).reshape(-1, 3)
    idx = np.arange(u.size).reshape(u.shape)
    q = np.stack([idx[:-1, :-1], idx[1:, :-1], idx[1:, 1:], idx[:-1, 1:]], -1).reshape(-1, 4)
    return v, np.concatenate([q[:, [0, 1, 2]], q[:, [0, 2, 3]]])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("scenes", nargs="+", type=Path, help="scene files, then the output")
    ap.add_argument("--spp", type=int, default=256, help="path-tracing samples per pixel")
    ap.add_argument("--size", default="480x360", help="output size; rendered at twice this")
    ap.add_argument("--frame", type=int, help="render this frame only (a still)")
    ap.add_argument("--ghost", type=float, default=0.07, help="the ghost's opacity per surface")
    ap.add_argument("--ghost-color", default=GHOST, help="the ghost's colour, linear r,g,b")
    args = ap.parse_args()
    *scenes, out = args.scenes
    ghost_color = tuple(float(x) for x in str(args.ghost_color).strip("()").split(","))
    w, h = (int(x) for x in args.size.split("x"))
    rw, rh = 2 * w, 2 * h

    from isaacsim import SimulationApp  # noqa: PLC0415

    app = SimulationApp({"headless": True, "width": rw, "height": rh, "renderer": "PathTracing"})
    import carb  # noqa: PLC0415
    import omni.replicator.core as rep  # noqa: PLC0415
    import omni.usd  # noqa: PLC0415
    from PIL import Image, ImageDraw, ImageFont  # noqa: PLC0415
    from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade, Vt  # noqa: PLC0415

    st = carb.settings.get_settings()
    st.set("/rtx/rendermode", "PathTracing")
    st.set("/rtx/pathtracing/spp", 32)
    st.set("/rtx/pathtracing/totalSpp", args.spp)
    st.set("/rtx/pathtracing/maxBounces", 6)
    st.set("/rtx/pathtracing/optixDenoiser/enabled", True)
    st.set("/rtx/raytracing/fractionalCutoutOpacity", True)  # a partly clear ghost, not a cutout
    st.set("/rtx/post/tonemap/op", 6)
    st.set("/rtx/post/histogram/enabled", False)
    st.set("/app/viewport/grid/enabled", False)  # no viewport axes or grid in the frames
    st.set("/persistent/app/viewport/displayOptions", 0)
    ctx = omni.usd.get_context()
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", round(h / 22))
    except OSError:
        font = ImageFont.load_default(size=round(h / 22))

    def render_scene(path: Path) -> tuple[list, float]:
        z = np.load(path)
        ctx.new_stage()
        stage = ctx.get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        mats = {}

        def material(key, color, rough, opacity=1.0):
            if key not in mats:
                m = UsdShade.Material.Define(stage, f"/World/Looks/m_{key}")
                sh = UsdShade.Shader.Define(stage, f"/World/Looks/m_{key}/s")
                sh.CreateIdAttr("UsdPreviewSurface")
                sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
                sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
                if key == "e5e8ea":
                    sh.CreateInput("clearcoat", Sdf.ValueTypeNames.Float).Set(0.15)
                if opacity < 1:  # matte and without reflections: a tint, not glass
                    sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(opacity)
                    sh.CreateInput("ior", Sdf.ValueTypeNames.Float).Set(1.0)
                m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
                mats[key] = m
            return mats[key]

        def checker_material():
            """The floor: 2 x 2 squares per texture repeat, one a tenth darker than the other."""
            png = Path(tempfile.mkdtemp()) / "checker.png"
            dark, light = (np.array(BACKDROP) * f for f in (0.9, 1.0))
            px = np.where((np.indices((256, 256)) // 128).sum(0)[..., None] % 2, dark, light)
            Image.fromarray((255 * px ** (1 / 2.2)).round().astype(np.uint8)).save(png)
            m = UsdShade.Material.Define(stage, "/World/Looks/floor")
            tex = UsdShade.Shader.Define(stage, "/World/Looks/floor/tex")
            tex.CreateIdAttr("UsdUVTexture")
            tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(str(png))
            tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
            for wrap in ("wrapS", "wrapT"):
                tex.CreateInput(wrap, Sdf.ValueTypeNames.Token).Set("repeat")
            st_ = UsdShade.Shader.Define(stage, "/World/Looks/floor/st")
            st_.CreateIdAttr("UsdPrimvarReader_float2")
            st_.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
            tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(
                st_.ConnectableAPI(), "result"
            )
            sh = UsdShade.Shader.Define(stage, "/World/Looks/floor/s")
            sh.CreateIdAttr("UsdPreviewSurface")
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
                tex.ConnectableAPI(), "rgb"
            )
            sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.6)
            m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
            return m

        def mesh(prim, v, f, mat, normals=None):
            me = UsdGeom.Mesh.Define(stage, prim)
            me.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.asarray(v, np.float32)))
            me.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(f)))
            me.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.asarray(f, np.int32).ravel()))
            me.CreateSubdivisionSchemeAttr("none")
            if normals is not None:
                me.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normals.astype(np.float32)))
                me.SetNormalsInterpolation("vertex")
            UsdShade.MaterialBindingAPI.Apply(me.GetPrim()).Bind(mat)
            return me

        def robot(root, ghost):
            ops = {}
            for i in range(int(z["ngeom"])):
                b = int(z[f"b{i}"])
                if b not in ops:
                    ops[b] = UsdGeom.Xform.Define(stage, f"{root}/b{b}").AddTransformOp()
                if ghost:
                    mat = material("ghost", ghost_color, 0.5, args.ghost)
                else:
                    rgba = z[f"c{i}"]
                    key = "".join(f"{int(x * 255):02x}" for x in rgba[:3])
                    color, rough = LOOK.get(key, (tuple(srgb_to_linear(rgba[:3])), 0.45))
                    mat = material(key, color, rough)
                me = mesh(f"{root}/b{b}/g{i}", z[f"v{i}"], z[f"f{i}"], mat)
                if ghost:
                    pv = UsdGeom.PrimvarsAPI(me.GetPrim())
                    pv.CreatePrimvar("doNotCastShadows", Sdf.ValueTypeNames.Bool).Set(True)
            return ops

        pos, quat = z["pos"], z["quat"]
        ops = robot("/World/robot", False)
        gops = robot("/World/ghost", True) if "gpos" in z.files and args.ghost > 0 else {}

        az, el = math.radians(float(z["view_azimuth"])), math.radians(float(z["view_elevation"]))
        fwd = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
        flat = fwd[:2] / np.linalg.norm(fwd[:2])
        right = np.array([flat[1], -flat[0]])

        # the floor up to the wall's foot, beyond the furthest the pelvis gets from the camera
        pelvis = pos[:, 1, :2] if not gops else np.concatenate([pos[:, 1, :2], z["gpos"][:, 1, :2]])
        far = (pelvis @ flat).max() + float(z["view_wall"])
        across = (pelvis @ right).mean()
        r_, a_ = np.meshgrid([across - 30, across + 30], [(pelvis @ flat).min() - 30, far])
        corners = (r_[..., None] * right + a_[..., None] * flat).reshape(-1, 2)
        fv = np.c_[corners, np.zeros(4)]
        ftri = np.array([[0, 1, 3], [0, 3, 2]])
        if np.cross(fv[1] - fv[0], fv[3] - fv[0])[2] < 0:
            ftri = ftri[:, [0, 2, 1]]
        floor = mesh("/World/floor", fv, ftri, checker_material())
        uv = UsdGeom.PrimvarsAPI(floor.GetPrim()).CreatePrimvar(
            "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex
        )
        uv.Set(Vt.Vec2fArray.FromNumpy((corners / (2 * CHECKER)).astype(np.float32)))
        v, tris = wall()
        v = np.c_[(across + v[:, :1]) * right + (far + v[:, 1:2]) * flat, v[:, 2]]
        fn = np.cross(v[tris[:, 1]] - v[tris[:, 0]], v[tris[:, 2]] - v[tris[:, 0]])
        if fn[:, 2].mean() < 0:
            tris, fn = tris[:, [0, 2, 1]], -fn
        nrm = np.zeros_like(v)
        for k in range(3):
            np.add.at(nrm, tris[:, k], fn)
        nrm /= np.linalg.norm(nrm, axis=1, keepdims=True)
        mesh("/World/wall", v, tris, material("backdrop", BACKDROP, 0.6), nrm)

        lights = []
        for name, (r, a, up), size, frac, col in LIGHTS:
            lt = UsdLux.RectLight.Define(stage, f"/World/{name}")
            lt.CreateWidthAttr(size)
            lt.CreateHeightAttr(size)
            lt.CreateIntensityAttr(KEY * frac)
            lt.CreateColorAttr(Gf.Vec3f(*col))
            off = r * right + a * flat
            lights.append((UsdGeom.Xformable(lt.GetPrim()).AddTransformOp(), off, up))
        dome = UsdLux.DomeLight.Define(stage, "/World/dome")
        dome.CreateIntensityAttr(300.0)
        dome.CreateColorAttr(Gf.Vec3f(0.6, 0.65, 0.75))

        cam = UsdGeom.Camera.Define(stage, "/World/cam")
        aperture = 36.0
        fov = math.radians(float(z["view_fov"]))
        cam.CreateHorizontalApertureAttr(aperture)
        cam.CreateVerticalApertureAttr(aperture * rh / rw)
        cam.CreateFocalLengthAttr(aperture * rh / rw / 2 / math.tan(fov / 2))
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 100))
        cam_op = UsdGeom.Xformable(cam.GetPrim()).AddTransformOp()

        def look(eye, target):
            m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
            return m.GetInverse()

        def pose(p, q):
            m = Gf.Matrix4d()
            m.SetRotate(Gf.Quatd(float(q[0]), Gf.Vec3d(*map(float, q[1:]))))
            return m.SetTranslateOnly(Gf.Vec3d(*map(float, p)))

        rp = rep.create.render_product("/World/cam", (rw, rh))
        ann = rep.AnnotatorRegistry.get_annotator("rgb")
        ann.attach(rp)
        for i in range(600):  # let the stage settle
            app.update()
            if ctx.get_stage_loading_status()[2] == 0 and i > 30:
                break
        frames = [args.frame] if args.frame is not None else range(len(pos))
        dist, aim_z = float(z["view_distance"]), float(z["view_aim_z"])
        images = []
        for f in frames:
            for b, op in ops.items():
                op.Set(pose(pos[f, b], quat[f, b]))
            for b, op in gops.items():
                op.Set(pose(z["gpos"][f, b], z["gquat"][f, b]))
            mid = (pos[f, 1, :2] + z["gpos"][f, 1, :2]) / 2 if gops else pos[f, 1, :2]
            aim = np.array([mid[0], mid[1], aim_z])
            for op, off, up in lights:
                op.Set(look((aim[0] + off[0], aim[1] + off[1], up), aim))
            cam_op.Set(look(aim - dist * fwd, aim))
            img = np.zeros(0)
            for _ in range(8):  # the first frames can come back empty while shaders compile
                rep.orchestrator.step(rt_subframes=max(1, args.spp // 32))
                img = np.asarray(ann.get_data())
                if img.size and img[..., :3].mean() > 0:
                    break
            im = Image.fromarray(img[..., :3]).resize((w, h), Image.LANCZOS)
            text = str(z["captions"][f]) if "captions" in z.files else str(z["label"])
            if text:
                ImageDraw.Draw(im).multiline_text(
                    (round(w / 34), round(h / 36)), text, fill=(25, 27, 31), font=font
                )
            images.append(im)
            print(f"{path.name} frame {f}", flush=True)
        rp.destroy()
        return images, float(z["fps"])

    results = [render_scene(p) for p in scenes]
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.suffix == ".webp" and args.frame is None:
        images, fps = results[0]
        images[0].save(
            out,
            save_all=True,
            append_images=images[1:],
            duration=round(1000 / fps),
            loop=0,
            quality=70,
            method=6,
        )
    else:  # stills, side by side
        tiles = [images[0] for images, _ in results]
        sheet = Image.new("RGB", (w * len(tiles), h))
        for i, t in enumerate(tiles):
            sheet.paste(t, (i * w, 0))
        sheet.save(out)
    print(f"wrote {out} ({out.stat().st_size // 1024} kB)")
    app.close()


if __name__ == "__main__":
    main()
