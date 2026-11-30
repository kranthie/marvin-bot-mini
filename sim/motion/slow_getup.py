"""Slow the get-up clips down, after retargeting and before the balance fix and conversion.

A person gets up from their back in about 2 s and from their front in about 3.5; the mini's
tracker, trained on the clips at that pace, reached a kneel from the front and fell back, and never
rose from its back, the shoulders at up to twice their rated load. This plays each get-up clip's
rise --slow times slower, with 1 s of lying before it and 1 s of standing after it (Kimodo's clips
lie for 2-4.5 s first and stand for up to 2.5 s after). The pelvis, its orientation (slerp) and the
joints are interpolated; the foot contact labels take the nearest frame. It did not help the tracker
get up (decisions 2026-11-30). Edits the retargeted and contact .npz files in place, so run it
once.

Usage (in the ProtoMotions environment):
  python sim/motion/slow_getup.py <retargeted dir> <contacts dir> [--slow 2]
"""

import argparse
from pathlib import Path

import numpy as np

# rad/s, the joints' speeds together: the get-up has begun above MOVING, and is done once they
# stay below STILL. (The pelvis height marks neither: on its back the robot's hips drop as it
# sits up, its trunk lifting off the carry handle)
MOVING, STILL = 1.5, 1.0
MARGIN = 1.0  # s kept before the rise and after standing


def slerp(a: np.ndarray, b: np.ndarray, u: np.ndarray) -> np.ndarray:
    """Per-row slerp of unit quaternions a to b by u."""
    dot = (a * b).sum(-1, keepdims=True)
    b = np.where(dot < 0, -b, b)
    dot = np.abs(dot).clip(-1, 1)
    th = np.arccos(dot)
    s = np.sin(th)
    small = s < 1e-6
    wa = np.where(small, 1 - u, np.sin((1 - u) * th) / np.where(small, 1, s))
    wb = np.where(small, u, np.sin(u * th) / np.where(small, 1, s))
    q = wa * a + wb * b
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("retargeted", type=Path)
    ap.add_argument("contacts", type=Path)
    ap.add_argument("--slow", type=float, default=2.0)
    a = ap.parse_args()
    for path in sorted(a.retargeted.glob("*getup*_retargeted.npz")):
        d = dict(np.load(path))
        cpath = a.contacts / path.name.replace("_retargeted", "_contacts")
        c = dict(np.load(cpath))
        fps = float(d["fps"])
        q = d["joint_angles"].astype(float)
        n = len(q)
        speed = np.linalg.norm(np.diff(q, axis=0), axis=1) * fps
        speed = np.convolve(speed, np.ones(5) / 5, "same")
        rise = int(np.argmax(speed > MOVING))
        stood = int(np.flatnonzero(speed > STILL)[-1]) + 1
        i0 = max(0, rise - int(MARGIN * fps))
        i1 = min(n - 1, stood + int(MARGIN * fps))
        src = np.arange(i0, i1 + 1e-9, 1 / a.slow)  # source frame of each new frame
        k = np.floor(src).astype(int).clip(max=i1 - 1)
        u = (src - k)[:, None]
        for key in ("base_frame_pos", "joint_angles"):
            v = d[key].astype(float)
            d[key] = ((1 - u) * v[k] + u * v[k + 1]).astype(np.float32)
        q = d["base_frame_wxyz"].astype(float)
        d["base_frame_wxyz"] = slerp(q[k], q[k + 1], u).astype(np.float32)
        c["foot_contacts"] = c["foot_contacts"][np.rint(src).astype(int)]
        np.savez(path, **d)
        np.savez(cpath, **c)
        print(
            f"{path.name}: frames {i0}-{i1} of {n} (moving from {rise / fps:.1f} s to "
            f"{stood / fps:.1f} s), {len(src) / fps:.1f} s at 1/{a.slow:g} speed"
        )


if __name__ == "__main__":
    main()
