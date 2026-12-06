"""Record the robot for tools/render_isaac.py: its geometry and every body's pose, frame by frame.

A scene file (.npz) holds the robot's meshes and boxes (the servos and electronics are boxes) in
their bodies' frames with their colours, each body's world position and orientation per frame,
optionally a second set of poses drawn as a translucent ghost (a tracker's reference motion), the
frame rate, and the camera: where it looks from (MuJoCo's azimuth and elevation, degrees), how far,
its vertical field of view and the height it aims at, following the pelvis.

Usage (from a script in this repo's environment):
  rec = Recorder(model, fps=15, view=View(azimuth=215, elevation=-8, distance=1.9))
  rec.add(data)                 # once per frame, after mj_forward or mj_step
  rec.add(data, ghost=ref)      # with the reference's pose as the ghost
  rec.add(data, caption="walk") # with a caption for this frame (else the label shows)
  rec.save("walk.npz", label="walk")
"""

from __future__ import annotations

from dataclasses import asdict, dataclass

import mujoco
import numpy as np

BOX_V = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float)
BOX_F = np.array(
    [[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1]]
    + [[2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]]
)


@dataclass
class View:
    azimuth: float = 215.0  # degrees, as MuJoCo's free camera
    elevation: float = -8.0
    distance: float = 1.9  # m from the aim point
    fov: float = 28.0  # vertical, degrees
    aim_z: float = 0.30  # m, the height it aims at
    wall: float = 1.2  # m from the aim point to where the backdrop starts curving up


def geometry(model: mujoco.MjModel) -> dict:
    """Every visible mesh and box of the robot (not the floor, not collision-only geoms), in its
    body's frame: vertices, triangles, colour (RGBA) and body index."""
    out, k = {}, 0
    kinds = (int(mujoco.mjtGeom.mjGEOM_MESH), int(mujoco.mjtGeom.mjGEOM_BOX))
    for g in range(model.ngeom):
        if int(model.geom_type[g]) not in kinds or model.geom_group[g] == 3:
            continue
        if model.geom_bodyid[g] == 0 or model.geom_rgba[g, 3] == 0:
            continue
        if int(model.geom_type[g]) == kinds[1]:
            v, f = BOX_V * model.geom_size[g], BOX_F
        else:
            m = model.geom_dataid[g]
            va, vn = model.mesh_vertadr[m], model.mesh_vertnum[m]
            fa, fn = model.mesh_faceadr[m], model.mesh_facenum[m]
            v, f = model.mesh_vert[va : va + vn], model.mesh_face[fa : fa + fn]
        rot = np.zeros(9)
        mujoco.mju_quat2Mat(rot, model.geom_quat[g])
        mat = model.geom_matid[g]
        out[f"v{k}"] = (v @ rot.reshape(3, 3).T + model.geom_pos[g]).astype(np.float32)
        out[f"f{k}"] = f.astype(np.int32)
        out[f"c{k}"] = model.mat_rgba[mat] if mat >= 0 else model.geom_rgba[g]
        out[f"b{k}"] = np.array(model.geom_bodyid[g])
        k += 1
    out["ngeom"] = np.array(k)
    return out


class Recorder:
    def __init__(self, model: mujoco.MjModel, fps: float, view: View | None = None):
        self.model, self.fps, self.view = model, fps, view or View()
        self.pos, self.quat, self.gpos, self.gquat, self.captions = [], [], [], [], []

    def add(
        self, data: mujoco.MjData, ghost: mujoco.MjData | None = None, caption: str | None = None
    ) -> None:
        """One frame: the robot's pose, the ghost's, and a caption for this frame alone."""
        if caption is not None:
            self.captions.append(caption)
        self.pos.append(data.xpos.copy())
        self.quat.append(data.xquat.copy())
        if ghost is not None:
            self.gpos.append(ghost.xpos.copy())
            self.gquat.append(ghost.xquat.copy())

    def save(self, path, label: str = "") -> None:
        extra = {}
        if self.gpos:
            extra = {"gpos": np.array(self.gpos, np.float32), "gquat": np.array(self.gquat)}
        if self.captions:
            extra["captions"] = np.array(self.captions)
        np.savez_compressed(
            path,
            pos=np.array(self.pos, np.float32),
            quat=np.array(self.quat),
            fps=np.array(float(self.fps)),
            label=np.array(label),
            **{f"view_{k}": np.array(v) for k, v in asdict(self.view).items()},
            **extra,
            **geometry(self.model),
        )
