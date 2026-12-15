"""Append training windows around the lowest pelvis poses in a packaged motion library.

Use the original full clips for replay and evaluation. Windows copy the source poses,
velocities and contact labels, including the approach and recovery on either side of
a hold. Their extra sampling weight is split equally across each selected clip's
windows, so a repeated squat doesn't crowd out a single pick-up.

In the ProtoMotions environment:
  python sim/motion/depth_windows.py motions.pt train.pt --clips squat pick_up
"""

import argparse
import math
from pathlib import Path

import numpy as np

FRAME_FIELDS = {"gts", "grs", "gvs", "gavs", "dvs", "dps", "contacts", "lrs", "goal_states"}
CLIP_FIELDS = {
    "length_starts",
    "motion_lengths",
    "motion_dt",
    "motion_num_frames",
    "motion_weights",
}


def depth_windows(height_m, dt, *, band_cm=1.0, min_hold_s=0.12, padding_s=0.75):
    """Half-open frame ranges around sustained lows, merging overlapping windows."""
    if (
        not all(math.isfinite(v) and v >= 0 for v in (dt, band_cm, min_hold_s, padding_s))
        or dt == 0
    ):
        raise ValueError("require positive sample period and finite nonnegative window settings")
    if len(height_m) < 2 or not np.isfinite(height_m).all():
        raise ValueError("require at least two finite pelvis heights")
    low = height_m <= np.min(height_m) + band_cm / 100 + 1e-8
    edges = np.flatnonzero(np.diff(low, prepend=False, append=False))
    padding = math.ceil(padding_s / dt)
    spans = []
    for start, stop in edges.reshape(-1, 2):
        if (stop - start - 1) * dt + 1e-8 < min_hold_s:
            continue
        lo, hi = max(0, start - padding), min(len(height_m), stop + padding)
        if spans and spans[-1][1] >= lo:
            lo = spans.pop()[0]
        spans.append((int(lo), int(hi)))
    return spans


def training_library(lib, clips, *, weight=4.0, **settings):
    """Copy a CPU library, preserving full clip indices, and add weighted windows."""
    if not clips or len(set(clips)) != len(clips):
        raise ValueError("select one or more distinct clips")
    if not math.isfinite(weight) or weight <= 0:
        raise ValueError("weight must be positive and finite")
    unknown = lib.keys() - FRAME_FIELDS - CLIP_FIELDS - {"motion_files"}
    if unknown:
        raise ValueError(f"unsupported motion library fields: {sorted(unknown)}")
    files = list(lib["motion_files"])
    names = [
        Path(f).stem.removeprefix("soma_").removeprefix("proto_").split("_keypoints")[0]
        for f in files
    ]
    slices = []
    metadata = {k: [] for k in CLIP_FIELDS}
    offset = len(lib["gts"])
    for clip in clips:
        if names.count(clip) != 1:
            raise ValueError(f"{clip!r} must match exactly one full clip")
        i = names.index(clip)
        first, count = int(lib["length_starts"][i]), int(lib["motion_num_frames"][i])
        if first < 0 or count < 2 or first + count > len(lib["gts"]):
            raise ValueError(f"invalid frame bounds for {clip!r}")
        dt = float(lib["motion_dt"][i])
        height = lib["gts"][first : first + count, 0, 2]
        ranges = depth_windows(height, dt, **settings)
        if not ranges or ranges == [(0, count)]:
            raise ValueError(f"{clip!r} has no distinct sustained low pose with these settings")
        for lo, hi in ranges:
            if hi - lo < 2:
                raise ValueError("a training window needs at least two frames")
            slices.append(slice(first + lo, first + hi))
            window = f"{clip}_depth_{lo}_{hi - 1}"
            if window in names:
                raise ValueError(f"{window} already exists. Start with the full reference library")
            files.append(str(Path(files[i]).with_name(window + ".motion")))
            metadata["length_starts"].append(offset)
            metadata["motion_lengths"].append((hi - lo - 1) * dt)
            metadata["motion_num_frames"].append(hi - lo)
            metadata["motion_dt"].append(dt)
            metadata["motion_weights"].append(weight / len(ranges))
            offset += hi - lo
    out = dict(lib, motion_files=tuple(files))
    for key, values in metadata.items():
        out[key] = np.concatenate((lib[key], np.asarray(values, dtype=lib[key].dtype)))
    for key in FRAME_FIELDS.intersection(lib):
        values = lib[key]
        if values is not None:
            if len(values) != len(lib["gts"]):
                raise ValueError(f"inconsistent frame count in {key}")
            out[key] = np.concatenate([values, *(values[s] for s in slices)])
    return out


def main():
    import torch

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("reference", type=Path)
    parser.add_argument("output", type=Path, help="new training file, never the reference")
    parser.add_argument("--clips", nargs="+", required=True)
    parser.add_argument("--weight", type=float, default=4.0, help="extra weight per selected clip")
    parser.add_argument("--band-cm", type=float, default=1.0)
    parser.add_argument("--min-hold-s", type=float, default=0.12)
    parser.add_argument("--padding-s", type=float, default=0.75)
    args = parser.parse_args()
    lib = torch.load(args.reference, map_location="cpu", weights_only=True)
    arrays = {k: v.numpy() if torch.is_tensor(v) else v for k, v in lib.items()}
    train = training_library(
        arrays,
        args.clips,
        weight=args.weight,
        band_cm=args.band_cm,
        min_hold_s=args.min_hold_s,
        padding_s=args.padding_s,
    )
    with args.output.open("xb") as f:
        torch.save(
            {k: torch.from_numpy(v) if isinstance(v, np.ndarray) else v for k, v in train.items()},
            f,
        )
    for i in range(len(lib["motion_files"]), len(train["motion_files"])):
        print(
            f"{Path(train['motion_files'][i]).name}: {train['motion_lengths'][i]:.2f} s, "
            f"weight {train['motion_weights'][i]:g}"
        )


if __name__ == "__main__":
    main()
