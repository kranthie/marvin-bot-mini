"""Replay, inspect and check every recorded pose of a motion library.

Run in the repository environment with sim and cad installed. The separate
ProtoMotions interpreter runs ONNX replay and produces the HTML frame inspector.
"""

import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def check_frames(clips, strict=False):
    """Always reject incomplete scoring and sustained errors on deep stances."""
    return [
        c["skill"]
        for c in clips
        if c["status"] in ("missing", "extra", "incomplete")
        or (c["gate_failed"] and (strict or c.get("controller") == "deep_stance"))
    ]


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
    geometry = {}
    audit = RolloutClearance()
    for path in paths:
        results = audit.scan(path, feet=True)
        for label, result in zip(("hands", "thighs", "feet"), results, strict=True):
            print(f"{path.stem} {label}: {result.summary()}", flush=True)
            if result.failed.any():
                geometry.setdefault(path.stem, []).append(label)
    flags = [c["skill"] for c in clips if c["gate_failed"]]
    passed = not (status or failures or geometry)
    report = dict(
        passed=passed,
        replay_exit=status,
        strict=args.strict,
        frame_flags=flags,
        frame_failures=failures,
        clearance_failures=geometry,
    )
    (out / "result.json").write_text(json.dumps(report, indent=2) + "\n")
    print(
        f"{'PASS' if passed else 'FAIL'}: {len(clips)} skills, {len(flags)} with frame findings, "
        f"{len(failures)} frame failures, {len(geometry)} clearance failures. "
        f"See {review / 'index.html'}"
    )
    return int(not passed)


if __name__ == "__main__":
    raise SystemExit(main())
