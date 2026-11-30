"""Put the soles of retargeted Marvin Bot Mini motions on the floor (Marvin Bot's fix).

ProtoMotions' converter lifts each motion until its lowest body origin is 4 cm above the floor,
which suits G1, whose foot origin sits about that high. The foot origin here is the ankle roll axis,
2.8 cm above the sole (6 cm on Marvin Bot, whose soles ended up to 4.6 cm below the floor with the
toe or heel down). This lifts each clip, as a whole, until the stance foot is on the floor: in each
frame the flatter foot's lowest collision-box corner, taking its 5th percentile over the clip.
(Lifting until the clip's single lowest corner touched the floor left the walks 3-5 cm in the air:
that corner is a toe or heel tipped 25-45 deg at push-off or heel strike, which the retargeted foot
reaches without raising the ankle, and the trackers hopped to follow.) Those tipped toes and heels
now dip up to 4 cm into the floor for a few frames. In the get-up clips, which lie on the floor
before they stand, the lowest corner of any body's box is put on the floor in every frame (the
scaled-down hips lie lower than the robot's trunk lets it). Edits the .motion files in place.

Usage (in the ProtoMotions environment):
  python sim/motion/fix_sole_height.py /path/to/ProtoMotions <folder of .motion files>
"""

import argparse
from itertools import product
from pathlib import Path

import mujoco
import numpy as np
import torch

FEET = ("left_foot_link", "right_foot_link")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("protomotions", type=Path)
    ap.add_argument("motions", type=Path)
    args = ap.parse_args()
    m = mujoco.MjModel.from_xml_path(
        str(args.protomotions / "protomotions/data/assets/mjcf/marvin_bot_mini.xml")
    )
    # each body's box corners in its body frame; motion body index = MuJoCo body id - 1 (world)
    corners = {}
    for b in sorted(set(m.geom_bodyid)):
        pts = []
        for g in np.flatnonzero(m.geom_bodyid == b):
            rot = np.zeros(9)
            mujoco.mju_quat2Mat(rot, m.geom_quat[g])
            for s in product((-1, 1), repeat=3):
                pts.append(m.geom_pos[g] + rot.reshape(3, 3) @ (np.array(s) * m.geom_size[g]))
        corners[b - 1] = torch.tensor(np.array(pts), dtype=torch.float32)
    for path in sorted(args.motions.glob("*.motion")):
        motion = torch.load(path, weights_only=False)
        pos, rot = motion["rigid_body_pos"], motion["rigid_body_rot"]  # rot is xyzw
        lowest, upright = {}, {}
        for i, pts in corners.items():
            x, y, z, w = rot[:, i].unbind(-1)
            # z row of each frame's rotation matrix; its z element is the foot's tilt cosine
            row = torch.stack(
                [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1
            )
            lowest[i] = (pos[:, i, 2:3] + row @ pts.T).min(-1).values
            upright[i] = row[:, 2]
        if "getup" in path.name:
            # lying, kneeling and standing: whatever is lowest is on the floor, frame by frame,
            # since the scaled-down hips lie lower than the robot's thicker trunk lets it
            lift = -torch.stack(list(lowest.values())).min(0).values
            motion["rigid_body_pos"] = pos + torch.nn.functional.pad(lift[:, None, None], (2, 0))
            vel = torch.from_numpy(np.gradient(lift.numpy(), 1 / motion["fps"]))
            motion["rigid_body_vel"][..., 2] += vel[:, None].to(pos.dtype)
            torch.save(motion, path)
            print(f"{path.name}: lifted {lift.min() * 100:+.1f} to {lift.max() * 100:+.1f} cm")
            continue
        else:
            left, right = (m.body(n).id - 1 for n in FEET)
            flat = torch.where(upright[left] >= upright[right], lowest[left], lowest[right])
        lift = -float(torch.quantile(flat, 0.05))
        motion["rigid_body_pos"] = pos + torch.tensor([0.0, 0.0, lift])
        torch.save(motion, path)
        print(f"{path.name}: lifted {lift * 100:+.1f} cm")


if __name__ == "__main__":
    main()
