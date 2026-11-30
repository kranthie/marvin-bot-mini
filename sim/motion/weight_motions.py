"""Set how often the tracker trains on given clips, in a packaged ProtoMotions motion file.

ProtoMotions draws each robot's clip in proportion to the file's motion weights (1 each as
motion_lib.py packages them). Its evaluator then re-weights them as training goes, scaling every
clip it tracks by the same factor and raising the ones it fails, so a clip given a higher weight
here stays that much more frequent among the ones it tracks. Clips that stay upright but short of
the reference, as the squat does, are not counted as failed, so they are weighted here. Edits the
file in place.

Usage (in the ProtoMotions environment):
  python sim/motion/weight_motions.py <motions.pt> squat=4 pick_up=4
"""

import argparse
from pathlib import Path

import torch


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("motions", type=Path)
    ap.add_argument("weights", nargs="+", help="clip=weight, the clip as in its file name")
    a = ap.parse_args()
    lib = torch.load(a.motions, weights_only=False)
    names = [Path(f).stem.removeprefix("soma_").split("_keypoints")[0] for f in lib["motion_files"]]
    w = lib["motion_weights"]
    for item in a.weights:
        clip, value = item.split("=")
        if clip not in names:
            raise SystemExit(f"no clip {clip!r}; the clips are {', '.join(names)}")
        w[names.index(clip)] = float(value)
    torch.save(lib, a.motions)
    print(", ".join(f"{n} {v:g}" for n, v in zip(names, w.tolist(), strict=True) if v != 1.0))


if __name__ == "__main__":
    main()
