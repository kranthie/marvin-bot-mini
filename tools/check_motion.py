"""Replay, inspect and check every recorded pose of a motion library.

Run in the repository environment with sim and cad installed. The separate
ProtoMotions interpreter runs ONNX replay and produces the HTML frame inspector.
"""

import argparse
import json
import math
import subprocess
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

# Use the replay's 20 cm body-error scale for absolute travel as well.
# A small pelvis-relative error alone can hide a missed sidestep.
MAX_TRAVEL_ERROR_CM = 20.0


def travel_errors(clips):
    """Read peak horizontal displacement errors measured in the initial heading."""
    peaks = {}
    for clip in clips:
        if clip["status"] in ("missing", "extra", "incomplete"):
            continue  # check_frames fails these, even if no path was recorded
        path = clip["metrics"]["path"]
        value = path["peak_abs_error"]
        if path["unit"] != "cm" or not math.isfinite(value) or value < 0:
            raise ValueError(f"invalid path metric for {clip['skill']}")
        peaks[f"{clip['reference_index']:03d}-{clip['skill']}"] = value
    return peaks


def check_frames(clips, strict=False):
    """Always reject incomplete scoring and sustained errors on deep stances."""
    return [
        c["skill"]
        for c in clips
        if c["status"] in ("missing", "extra", "incomplete")
        or (c["gate_failed"] and (strict or c.get("controller") == "deep_stance"))
    ]


def check_pose_samples(clips, poses, control_dt, physics_dt):
    """Require the initial pose and every substep for each control interval."""
    import numpy as np

    if not all(math.isfinite(t) and t > 0 for t in (control_dt, physics_dt)):
        raise ValueError("invalid replay timing")
    # Match replay_mujoco's rounding of the ONNX controller period.
    substeps = round(control_dt / physics_dt)
    if substeps < 1:
        raise ValueError("no physics samples per control step")
    for clip in clips:
        if clip["status"] in ("missing", "extra", "incomplete"):
            continue  # already rejected by check_frames
        name = f"{clip['reference_index']:03d}-{clip['skill']}"
        expected = 1 + (clip["frame_count"] - 1) * substeps
        with np.load(poses / f"{name}.npz", allow_pickle=False) as samples:
            fps = samples["fps"]
            if fps.ndim != 0 or not math.isclose(float(fps), 1 / physics_dt, rel_tol=1e-6):
                raise ValueError(f"{name}: physics sample rate does not match replay")
            actual = len(samples["joint_angles"])
        if actual != expected:
            raise ValueError(f"{name}: expected {expected} physics samples, got {actual}")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("onnx", type=Path)
    ap.add_argument("motions", type=Path)
    ap.add_argument("out", type=Path, help="new directory for one test condition")
    ap.add_argument("--proto", type=Path, required=True, help="ProtoMotions checkout")
    ap.add_argument(
        "--python", type=Path, required=True, help="Python executable in its environment"
    )
    ap.add_argument(
        "--strict", action="store_true", help="reject sustained frame errors in every skill"
    )
    ap.add_argument("--odometry", choices=("truth", "feet", "imu"), default="truth")
    ap.add_argument("--voltage", type=float, default=11.1)
    ap.add_argument("--delay-ms", type=float, default=10.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--learned-plan", type=Path)
    ap.add_argument(
        "--precision", action="store_true", help="enable experimental gesture and travel assistance"
    )
    args = ap.parse_args()
    from cad.check_rollout_clearance import RolloutClearance

    out = args.out.resolve()
    if out.exists():
        ap.error("choose a new output directory")
    out.mkdir(parents=True)
    run, poses, review = out / "run.pt", out / "poses", out / "review"
    motions = args.motions.resolve()

    def proto(script, *options):
        # Preserve the virtualenv executable symlink.
        return subprocess.run(
            [args.python.absolute(), ROOT / "sim" / "motion" / script, *options],
            cwd=args.proto,
            check=False,
        ).returncode

    status = proto(
        "replay_mujoco.py",
        args.onnx.resolve(),
        motions,
        run,
        "--covers",
        "--assist",
        "--record-drives",
        "--physics-poses",
        poses,
        "--odometry",
        args.odometry,
        "--seed",
        str(args.seed),
        "--voltage",
        str(args.voltage),
        "--delay-ms",
        str(args.delay_ms),
        *(["--learned-plan", args.learned_plan.resolve()] if args.learned_plan else []),
        *(["--precision"] if args.precision else []),
    )
    # Replay writes its evidence before exiting on a failed motion. Inspect
    # those runs too, but never accept a partial or failed command.
    if not run.is_file() or proto("diagnose_tracking.py", run, motions, review):
        return 1
    clips = json.loads((review / "summary.json").read_text())["clips"]
    quality = json.loads((poses / "quality.json").read_text())
    paths = sorted(poses.glob("*.npz"))
    if not clips or len(paths) != len(clips) or {p.stem for p in paths} != set(quality["clips"]):
        raise ValueError("incomplete physics pose files")
    failures = check_frames(clips, args.strict)
    peaks = travel_errors(clips)
    if not failures and set(peaks) != set(quality["clips"]):
        raise ValueError("frame review does not match replay clip identifiers")
    metadata = yaml.safe_load(args.onnx.resolve().with_suffix(".yaml").read_text())
    check_pose_samples(clips, poses, metadata["timing"]["control_dt"], quality["physics_dt"])
    path_failures = [k for k, v in peaks.items() if v > MAX_TRAVEL_ERROR_CM]
    geometry = {}
    gaps = {}
    audit = RolloutClearance()
    for path in paths:
        results = audit.scan(path, feet=True)
        gaps[path.stem] = {}
        for label, result in zip(("hands", "thighs", "feet"), results, strict=True):
            gaps[path.stem][label] = {
                "minimum_mm": float(result.closest),
                "lower_bound_only": result.pair is None,
                "samples": len(result.failed),
                "below_threshold": int(result.failed.sum()),
            }
            print(f"{path.stem} {label}: {result.summary()}", flush=True)
            if result.failed.any():
                geometry.setdefault(path.stem, []).append(label)
    flags = [c["skill"] for c in clips if c["gate_failed"]]
    passed = not (status or failures or path_failures or geometry)
    report = dict(
        passed=passed,
        replay_exit=status,
        strict=args.strict,
        precision=args.precision,
        frame_flags=flags,
        frame_failures=failures,
        max_travel_error_cm=MAX_TRAVEL_ERROR_CM,
        peak_travel_errors_cm=peaks,
        travel_failures=path_failures,
        clearances=gaps,
        clearance_failures=geometry,
    )
    (out / "result.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    for clip in path_failures:
        print(f"{clip} travel error {peaks[clip]:.2f} cm exceeds {MAX_TRAVEL_ERROR_CM:g} cm")
    print(
        f"{'PASS' if passed else 'FAIL'}: {len(clips)} skills, {len(flags)} with frame findings, "
        f"{len(failures)} frame failures, {len(path_failures)} travel failures, "
        f"{len(geometry)} clearance failures. "
        f"See {review / 'index.html'}"
    )
    return int(not passed)


if __name__ == "__main__":
    raise SystemExit(main())
