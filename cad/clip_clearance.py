"""Read a retargeted clip in the generated training MJCF's joint order for CAD checks."""

import sys
import zipfile

import mujoco
import numpy as np

from sim.motion.setup_protomotions import NAME, URDF, joint_specs, mjcf


class ClipClearance:
    def __init__(self):
        # retarget_mini.py verifies PyRoki's columns against this generated MJCF's joint order.
        xml, self.order = mjcf(joint_specs(), URDF.with_name(f"{NAME}_covers.urdf"))
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)
        self.qadr = [self.model.joint(name).qposadr[0] for name in self.order]

    def angles(self, path):
        with np.load(path, allow_pickle=False) as clip:
            q = clip["joint_angles"]
            if (
                q.dtype.kind not in "iuf"
                or q.ndim != 2
                or q.shape[1] != len(self.order)
                or not len(q)
                or not np.isfinite(q).all()
            ):
                raise ValueError(f"expected frames of {len(self.order)} finite joint angles")
            for key, width in (("base_frame_pos", 3), ("base_frame_wxyz", 4)):
                if key in clip:
                    base = clip[key]
                    if base.shape != (len(q), width):
                        raise ValueError(f"{key} and joint_angles must describe the same frames")
                    if base.dtype.kind not in "iuf" or not np.isfinite(base).all():
                        raise ValueError(f"expected finite {key}")
        return q

    def check(self, path, min_gap_mm=0.0):
        try:
            q = self.angles(path)
        except (OSError, EOFError, KeyError, ValueError, TypeError, zipfile.BadZipFile) as exc:
            print(f"{path}: invalid retargeted NPZ ({exc})", file=sys.stderr)
            return 1
        return self._report(path.name, q, min_gap_mm)
