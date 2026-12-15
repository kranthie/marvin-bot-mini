"""Render the detailed CAD assembly on a photographic sweep with Mitsuba.

Install the studio, sim and cad extras. The inputs are the static assemblies from
tools/render_robot.py --cad-stills, in metres. Positive rotations show the right side.

    python tools/render_robot.py --cad-stills outputs/studio
    python tools/render_studio.py outputs/studio/assembly_covers.npz view.png --angles 30
"""

import argparse
import tempfile
from pathlib import Path

import mitsuba as mi
import numpy as np
import trimesh

mi.set_variant("llvm_ad_rgb")
T = mi.ScalarTransform4f

# Linear albedo and microfacet roughness. The visor is smooth black PETG.
FINISHES = {
    "petg": ((0.72, 0.735, 0.74), 0.235),
    "visor": ((0.005, 0.007, 0.011), 0.082),
    "petg_black": ((0.021, 0.025, 0.032), 0.36),
    "pa_cf": ((0.026, 0.030, 0.036), 0.51),
    "servo": ((0.012, 0.015, 0.020), 0.39),
    "pack": ((0.019, 0.024, 0.029), 0.35),
    "tpu": ((0.020, 0.023, 0.028), 0.61),
}


def rgb(value):
    return {"type": "rgb", "value": list(value)}


def light(pos, target, power, size):
    return {
        "type": "rectangle",
        "to_world": T.look_at(origin=pos, target=target, up=[0, 0, 1]) @ T.scale([*size, 1]),
        "emitter": {"type": "area", "radiance": rgb(power)},
    }


def surface(path, mesh, base, rough, metal=False, smooth=False):
    if smooth:
        mesh = trimesh.graph.smooth_shade(mesh, angle=np.radians(32), facet_minarea=None)
    path.write_bytes(trimesh.exchange.ply.export_ply(mesh, vertex_normal=smooth))
    if metal:
        bsdf = {"type": "roughconductor", "material": "Al", "alpha": rough, "distribution": "ggx"}
    else:
        bsdf = {
            "type": "roughplastic",
            "diffuse_reflectance": rgb(base),
            "alpha": rough,
            "distribution": "ggx",
        }
    return {"type": "ply", "filename": str(path), "face_normals": not smooth, "bsdf": bsdf}


def sweep(floor):
    arc = np.linspace(0, np.pi / 2, 64)
    x = np.r_[6, -0.45 - 0.85 * np.sin(arc), -1.30]
    z = floor + np.r_[0, 0.85 * (1 - np.cos(arc)), 4]
    v = [[a, b, c] for a, c in zip(x, z, strict=True) for b in (-5, 5)]
    f = [t for i in range(0, len(v) - 2, 2) for t in ([i, i + 1, i + 2], [i + 2, i + 1, i + 3])]
    return trimesh.Trimesh(v, f, process=False)


def setup(stage, args, tmp):
    floor = -stage["pos"][0, 1, 2]
    w, h = args.size
    target = np.array([0, 0, floor + args.aim])
    cam = T.look_at(origin=target + [2.0, 0, 0.25], target=target, up=[0, 0, 1])
    scene = {
        "type": "scene",
        "integrator": {"type": "path", "max_depth": 5, "rr_depth": 4},
        "sensor": {
            "type": "orthographic",
            "to_world": cam @ T.scale(0.5 * args.height * w / h),
            "film": {
                "type": "hdrfilm",
                "width": w,
                "height": h,
                "filter": {"type": "gaussian", "stddev": 0.48},
            },
            "sampler": {"type": "multijitter"},
        },
        "sky": {"type": "constant", "radiance": rgb([0.25, 0.28, 0.34])},
        "key": light([1.25, -0.91, 1.75], [0, 0, 0.1], [5.2, 5.1, 4.94], [1.17, 0.72]),
        "rim": light([-0.70, 0.87, 0.80], [0, 0, 0.12], [5.0, 5.6, 6.5], [0.25, 0.95]),
        "fill": light([0.78, 1.48, 0.56], [0, 0, 0.15], [1.55, 1.70, 1.83], [0.53, 0.74]),
        "strip": light([0.19, -1.05, 0.38], [0, 0, 0.13], [2.9, 3, 3.25], [0.085, 0.88]),
        "floor": surface(tmp / "floor.ply", sweep(floor - 0.00001), [0.400, 0.468, 0.54], 0.81),
    }
    for i in range(int(stage["ngeom"])):
        finish = str(stage[f"finish{i}"])
        color, rough = FINISHES.get(finish, (np.clip(stage[f"c{i}"][:3] ** 2, 0.014, 0.76), 0.32))
        copies = []
        for j, degrees in enumerate(args.angles):
            transform = trimesh.transformations.rotation_matrix(np.radians(degrees), [0, 0, 1])
            transform[1, 3] = (j - (len(args.angles) - 1) / 2) * args.spacing
            mesh = trimesh.Trimesh(stage[f"v{i}"], stage[f"f{i}"], process=False)
            copies.append(mesh.apply_transform(transform))
        mesh = trimesh.util.concatenate(copies)
        scene[finish] = surface(
            tmp / (finish + ".ply"),
            mesh,
            color,
            rough,
            metal=finish == "metal",
            smooth=finish in ("petg", "petg_black", "visor"),
        )
    return mi.load_dict(scene)


def denoise(library, scene, frame):
    """Filter the linear render with Open Image Denoise 2 and geometry guides."""
    import ctypes as ct

    ptr, name, integer, size = ct.c_void_p, ct.c_char_p, ct.c_int, ct.c_size_t
    oidn = ct.CDLL(library)

    def api(function, ret, *args):
        fn = getattr(oidn, "oidn" + function)
        fn.argtypes = args
        fn.restype = ret
        return fn

    def check(device):
        message = name()
        if api("GetDeviceError", integer, ptr, ct.POINTER(name))(device, ct.byref(message)):
            raise RuntimeError(message.value.decode())

    guides = mi.load_dict({"type": "aov", "aovs": "albedo:albedo,normal:sh_normal"})
    aux = np.asarray(mi.render(scene, integrator=guides, spp=16))
    rgb = np.ascontiguousarray(frame, dtype=np.float32)
    height, width, _ = rgb.shape
    buffers = {
        b"color": rgb,
        b"albedo": np.ascontiguousarray(aux[:, :, :3]),
        b"normal": np.ascontiguousarray(aux[:, :, 3:6]),
        b"output": np.empty_like(rgb),
    }
    dev = api("NewDevice", ptr, integer)(1)  # CPU
    if not dev:
        raise RuntimeError("Open Image Denoise could not create a CPU device")
    try:
        api("CommitDevice", None, ptr)(dev)
        check(dev)
        rt = api("NewFilter", ptr, ptr, name)(dev, b"RT")
        check(dev)
        try:
            bind = api(
                "SetSharedFilterImage", None, ptr, name, ptr, integer, size, size, size, size, size
            )
            for key, a in buffers.items():
                bind(rt, key, a.ctypes.data, 3, width, height, 0, 0, 0)  # FLOAT3
            api("SetFilterBool", None, ptr, name, ct.c_bool)(rt, b"hdr", True)
            api("SetFilterBool", None, ptr, name, ct.c_bool)(rt, b"cleanAux", True)
            api("CommitFilter", None, ptr)(rt)
            check(dev)
            api("ExecuteFilter", None, ptr)(rt)
            check(dev)
        finally:
            api("ReleaseFilter", None, ptr)(rt)
    finally:
        api("ReleaseDevice", None, ptr)(dev)
    return mi.TensorXf(buffers[b"output"])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--angles", type=float, nargs="+", default=[30.0])
    p.add_argument("--aim", type=float, default=0.31, help="Camera target above ground (m)")
    p.add_argument("--height", type=float, default=0.71, help="Height of shot (m)")
    p.add_argument("--spacing", type=float, default=0.37, help="Distance between views (m)")
    p.add_argument("--size", type=int, nargs=2, default=[900, 1200])
    p.add_argument("--samples", type=int, default=256)
    p.add_argument("--oidn", help="Optional Open Image Denoise 2 shared library")
    args = p.parse_args()
    if min(*args.size, args.height, args.samples) <= 0:
        p.error("Size, height and sample count must be positive.")
    with tempfile.TemporaryDirectory() as d, np.load(args.source) as source:
        scene = setup(source, args, Path(d))
        import drjit as dr

        frame = 0
        for i in range(0, args.samples, 64):
            n = min(64, args.samples - i)
            frame = frame + mi.render(scene, spp=n, seed=i + 31) * (n / args.samples)
            dr.eval(frame)
            print(i + n, flush=True)
        if args.oidn:
            frame = denoise(args.oidn, scene, frame)
        mi.util.write_bitmap(str(args.output), frame, write_async=False)


if __name__ == "__main__":
    main()
