"""Review every frame of a motion rollout and optionally gate sustained tracking errors.

From the ProtoMotions checkout, using the training environment:
    python /path/to/diagnose_tracking.py rollout.pt reference.pt review --fail-on-findings
"""

import argparse
import json
import xml.etree.ElementTree as ET
from dataclasses import asdict, fields
from html import escape
from pathlib import Path
from urllib.parse import urlencode

import numpy as np

if __package__:
    from .frame_diagnostics import Limits, analyze_clip
    from .inspection_model import inspection_model
    from .replay_telemetry import file_sha256, skill_name
else:
    from frame_diagnostics import Limits, analyze_clip
    from inspection_model import inspection_model
    from replay_telemetry import file_sha256, skill_name


CHANNELS = ("height", "path", "heading", "tilt", "body", "joint")
DRIVE_GAPS = {
    "mean_abs_issued_minus_reference_deg": "issued command vs. target pose",
    "mean_abs_applied_minus_issued_deg": "delayed vs. issued command",
    "mean_abs_actual_minus_applied_deg": "measured pose vs. applied command",
}


def skeleton(path):
    world = ET.parse(path).find("worldbody")
    if world is None:
        raise ValueError(f"no worldbody in {path}")
    bodies = list(world.iter("body"))
    names = [b.attrib["name"] for b in bodies]
    parents = {child: i for i, b in enumerate(bodies) for child in b.findall("body")}
    joints = [j.attrib["name"] for j in world.iter("joint") if j.get("type") != "free"]
    return names, [parents.get(b, -1) for b in bodies], joints


def match_clips(reference_names, rollout_names):
    """Use full identifiers first, falling back to unique basenames for moved libraries."""
    matched = {}
    for i, name in enumerate(rollout_names):
        hits = [j for j, f in enumerate(reference_names) if f == name]
        if not hits:
            hits = [j for j, f in enumerate(reference_names) if Path(f).name == Path(name).name]
        if len(hits) != 1 or hits[0] in matched:
            raise ValueError(f"cannot match rollout {name!r} to one unique reference clip")
        matched[hits[0]] = i
    return matched


def clip_view(lib, index):
    start, length = int(lib["length_starts"][index]), int(lib["motion_num_frames"][index])
    if start < 0 or length < 0 or any(start + length > len(lib[k]) for k in ("gts", "grs", "dps")):
        raise ValueError(f"invalid clip bounds at index {index}")
    span = slice(start, start + length)
    return {k: lib[k][span] for k in ("gts", "grs", "dps")}, float(lib["motion_dt"][index]), span


def drive_view(trace, span, frames, joints):
    if list(trace["joint_names"]) != joints:
        raise ValueError("recorded joint order differs from the supplied MJCF")
    shape = frames["actual_joint_deg"].shape
    drive = {}
    for key, label in (
        ("reference_rad", "reference"),
        ("policy_rad", "policy"),
        ("requested_rad", "requested"),
        ("issued_rad", "issued"),
        ("applied_mean_rad", "applied"),
        ("peak_abs_torque_nm", "torque"),
        ("pwm_saturated_fraction", "pwm"),
    ):
        if key in ("policy_rad", "requested_rad") and key not in trace:
            continue
        a = np.asarray(trace[key][span])
        if a.shape != shape or not np.isfinite(a[1:]).all():
            raise ValueError(f"invalid recorded {key} for this clip")
        drive[label] = np.rad2deg(a) if key.endswith("_rad") else a
    if not np.allclose(drive.pop("reference"), frames["reference_joint_deg"], atol=0.003):
        raise ValueError(
            "drive reference differs from the aligned target; check library and timing"
        )
    limits = np.rad2deg(np.asarray(trace["joint_limits_rad"]))
    if (
        limits.shape != (len(joints), 2)
        or not np.isfinite(limits).all()
        or np.any(limits[:, 0] > limits[:, 1])
    ):
        raise ValueError("invalid joint limits in drive trace")
    drive["limits"] = limits
    if np.any(drive["torque"][1:] < 0):
        raise ValueError("invalid negative peak torque in drive trace")
    pwm = drive["pwm"][1:]
    if np.any((pwm < 0) | (pwm > 1 + 1e-6)):
        raise ValueError("invalid PWM saturation fraction in drive trace")
    return drive


def joint_evidence(events, frames, drive, joints):
    """Describe the intervals leading into a sustained joint error, including delayed commands."""
    for e in events:
        if e["channel"] != "joint":
            continue
        j = joints.index(e["name"])
        # Frame zero is the reset pose. There is no incoming command.
        ids = slice(max(1, e["start_frame"]), e["end_frame"] + 1)
        issued = drive["issued"][ids, j]
        if not len(issued):
            continue
        ref = frames["reference_joint_deg"][ids, j]
        applied = drive["applied"][ids, j]
        actual = frames["actual_joint_deg"][ids, j]
        lo, hi = drive["limits"][j]
        e["drive"] = {
            "mean_abs_issued_minus_reference_deg": float(np.mean(abs(issued - ref))),
            "mean_abs_applied_minus_issued_deg": float(np.mean(abs(applied - issued))),
            "mean_abs_actual_minus_applied_deg": float(np.mean(abs(actual - applied))),
            "issued_outside_range_fraction": float(np.mean((issued < lo) | (issued > hi))),
            "pwm_saturated_fraction": float(np.mean(drive["pwm"][ids, j])),
            "peak_abs_torque_nm": float(np.max(drive["torque"][ids, j])),
        }
        if "requested" in drive:
            requested = drive["requested"][ids, j]
            e["drive"]["mean_abs_requested_minus_issued_deg"] = float(
                np.mean(abs(requested - issued))
            )
        e["drive"]["largest_gap"] = max(DRIVE_GAPS, key=lambda key: e["drive"][key])


def browser_array(array, digits=2):
    # JSON has no NaN. A recorded reset pose has no preceding drive measurements.
    a = np.asarray(array, dtype=float).round(digits)
    return a.tolist() if np.isfinite(a).all() else np.where(np.isfinite(a), a, None).tolist()


def write_clip(path, template, summary, frames, drive, bodies, parents, joints, model):
    pose_keys = (
        "time_s",
        "reference_frame",
        "actual_body_cm",
        "reference_body_cm",
        "root_error_cm",
        "root_path_error_cm",
        "heading_error_deg",
        "tilt_error_deg",
        "body_local_error_cm",
        "actual_joint_deg",
        "reference_joint_deg",
    )
    payload = {
        "summary": summary,
        "bodies": bodies,
        "parents": parents,
        "joints": joints,
        "model": model,
        "frames": {k: browser_array(frames[k], 4 if k == "time_s" else 2) for k in pose_keys},
        "drive": {k: browser_array(v, 3) for k, v in drive.items()} if drive is not None else None,
    }
    if model:
        for key in ("reference_body_xyzw", "actual_body_xyzw"):
            payload["frames"][key] = browser_array(frames[key], 6)
    raw = json.dumps(payload, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")
    path.write_text(template.replace("<!--CLIP_DATA-->", raw), encoding="utf-8")


def write_index(out, result):
    rows = []
    for s in result["clips"]:
        anchor = escape(s["skill"])
        if "page" in s:
            anchor = f'<a href="{s["page"]}">{anchor}</a>'
        if s.get("controller") == "deep_stance":
            anchor += "<small>Deep stance</small>"
        elif s.get("controller") == "planted_gesture":
            anchor += "<small>Planted gesture</small>"
        elif s.get("controller") == "assisted_arms":
            anchor += "<small>Assisted arms</small>"
        elif s.get("controller") == "guarded_policy":
            anchor += "<small>Guarded policy</small>"
        joint_event = max(
            (e for e in s["events"] if "drive" in e),
            key=lambda e: e["duration_s"],
            default=None,
        )
        if joint_event is not None:
            joint = joint_event["name"]
            drive = joint_event["drive"]
            key = drive["largest_gap"]
            jump = urlencode({"frame": joint_event["peak_frame"], "joint": joint})
            anchor += (
                f'<small><a href="{s["page"]}#{escape(jump)}">{escape(joint)}</a>, '
                f"{joint_event['duration_s']:.2f} s · {DRIVE_GAPS[key]} {drive[key]:.1f}°</small>"
            )
        reason = {
            "missing": "Missing rollout",
            "incomplete": "Incomplete",
            "extra": "Extra rollout frames",
            "flagged": "Review",
            "clear": "Within limits",
        }[s["status"]]
        height = s.get("metrics", {}).get("height", {}).get("peak_abs_error")
        height = f"{height:.1f} cm" if height is not None else "—"
        depth = "—"
        if "pelvis_depth" in s:
            d = s["pelvis_depth"]
            depth = (
                f'<a href="{s["page"]}#frame={d["reference_min_frame"]}">'
                f"{d['reference_min_cm']:.1f} / {d['actual_at_reference_min_cm']:.1f} cm</a>"
                f"<small>{d['simultaneous_hold_s']:.2f} of {d['reference_hold_s']:.2f} s</small>"
            )
        rows.append(
            f"<tr><th>{anchor}</th><td>{reason}</td><td>{s['frame_count']}</td>"
            f"<td>{len(s['events'])}</td><td>{height}</td><td>{depth}</td><td>"
            f"{'Fail' if s['gate_failed'] else 'Pass'}</td></tr>"
        )
    limits = result["limits"]
    margin = result.get("command_margin_deg")
    guard = ""
    if margin is not None:
        guard = (
            f"<p>Joint commands were limited to their ranges with a {float(margin):g}° "
            "margin above the coupled shoulder-roll limit. The issued command includes "
            "that correction.</p>"
        )
    if result.get("hand_clearance_mm") is not None:
        guard += (
            f"<p>Hand clearance steering starts at a predicted gap of "
            f"{result['hand_clearance_mm']:g} mm. Check actual clearances separately "
            "on the physics samples. In deep stance, a planned servo command with "
            "ankle feedback replaces the policy output.</p>"
        )
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Motion tracking review</title>
<style>body{{max-width:65rem;margin:3rem auto;padding:0 1rem;font:16px/1.5 system-ui;color:#172b37}}
small{{display:block;max-width:32rem;color:#455f6a;font-weight:normal}}
table{{width:100%;border-collapse:collapse}}
td,th{{text-align:left;padding:.5rem;border-bottom:1px solid #d8dfe3}}
a{{color:#005d77}}h1{{margin-bottom:.4rem}}p{{max-width:50rem}}@media(max-width:38rem){{td,th{{padding:.25rem}}}}</style>
<h1>Motion tracking review</h1><p>{result["frames"]} frames across {len(rows)} selected skills.
Open a skill to inspect both poses and scrub the timeline. For skills with a drive trace,
the joint link shows the longest sustained joint error and its largest mean angular gap.</p>
{guard}
<p>Review limits are {limits["height_cm"]:g} cm in pelvis height,
{limits["path_cm"]:g} cm in travel,
{limits["heading_deg"]:g}° in heading, {limits["tilt_deg"]:g}° in tilt, {limits["body_cm"]:g} cm per
body and {limits["joint_deg"]:g}° per joint. A sustained error spans at least
{limits["min_duration_s"]:g} s. The gate checks {", ".join(result["gate_channels"])}
and full frame coverage.</p>
<p>The depth link jumps to the lowest target pelvis height and compares it with replay at
that frame. The times show the longest continuous span both are within 1 cm of that height
against the target’s longest span. Both use the scored frames only.</p>
<table><thead><tr><th>Skill</th><th>Result</th><th>Frames</th><th>Intervals</th>
<th>Peak height error</th><th>Depth<br>Target / replay</th><th>Gate</th></tr></thead>
<tbody>{"".join(rows)}</tbody></table>
<p><a href="summary.json">Machine-readable results</a></p></html>"""
    (out / "index.html").write_text(html, encoding="utf-8")
    (out / "summary.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")


def diagnose(args):
    import torch

    rollout, ref = (
        torch.load(p, map_location="cpu", weights_only=True) for p in (args.rollout, args.reference)
    )
    trace = rollout.get("drive_trace")
    alignment = args.alignment
    if alignment is None:
        if rollout.get("reference_sampling") != "motion_player":
            raise ValueError("unmarked rollout: specify --alignment player, newton or time")
        alignment = "player"
    if trace and trace.get("reference_sha256"):
        if file_sha256(args.reference) != trace["reference_sha256"]:
            raise ValueError(
                "the supplied reference file differs from the one used to record drives"
            )
    bodies, parents, joints = skeleton(args.mjcf)
    if trace and "body_names" in trace and list(trace["body_names"]) != bodies:
        raise ValueError("recorded body order differs from the supplied MJCF")
    refs = list(map(str, ref["motion_files"]))
    pred_names = rollout.get("motion_files")
    if pred_names is None:
        raise ValueError("rollout has no motion_files identifiers; cannot pair clips reliably")
    matched = match_clips(refs, list(map(str, pred_names)))
    controllers = rollout.get("clip_controllers", ["policy"] * len(pred_names))
    if len(controllers) != len(pred_names):
        raise ValueError("expected one controller per clip")
    selected = list(range(len(refs)))
    if args.clip:
        selected = []
        for wanted in args.clip:
            hits = [
                i
                for i, path in enumerate(refs)
                if wanted in (path, Path(path).name, skill_name(path))
            ]
            if len(hits) != 1:
                raise ValueError(f"--clip {wanted!r} must identify one reference")
            if hits[0] not in selected:
                selected.append(hits[0])
    if not selected:
        raise ValueError("empty reference library")
    limits = Limits(**{field.name: getattr(args, field.name) for field in fields(Limits)})
    gate_channels = list(dict.fromkeys(args.gate_channel or CHANNELS))
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    template = Path(__file__).with_name("tracking_frame.html").read_text(encoding="utf-8")
    model = inspection_model(bodies)
    renderer = Path(__file__).with_name("inspection_model.js").read_text(encoding="utf-8")
    template = template.replace("/* MODEL_RENDERER */", renderer)
    clips = []
    for i in selected:
        s = {"skill": skill_name(refs[i]), "reference": refs[i], "reference_index": i}
        pi = matched.get(i)
        if pi is None or int(rollout["motion_num_frames"][pi]) == 0:
            s.update(status="missing", frame_count=0, complete=False, events=[], gate_failed=True)
        else:
            pred, pdt, span = clip_view(rollout, pi)
            s["controller"] = controllers[pi]
            target, rdt, _ = clip_view(ref, i)
            if alignment == "player" and "control_dt" in rollout:
                pdt = float(rollout["control_dt"])
            if alignment == "newton" and "motion_lengths" in ref:
                target["motion_length"] = float(ref["motion_lengths"][i])
            summary, frames = analyze_clip(
                pred, pdt, target, rdt, bodies, joints, limits=limits, alignment=alignment
            )
            s.update(summary)
            if not s["complete"]:
                s["status"] = "incomplete"
            elif s["unscored_tail_frames"]:
                s["status"] = "extra"
            else:
                s["status"] = "flagged" if s["events"] else "clear"
            s["gate_failed"] = s["status"] in ("incomplete", "extra") or any(
                e["channel"] in gate_channels for e in s["events"]
            )
            s["page"] = f"clip-{i:03d}.html"
            scored_span = slice(span.start, span.start + s["frame_count"])
            drive = drive_view(trace, scored_span, frames, joints) if trace is not None else None
            if drive is not None:
                joint_evidence(s["events"], frames, drive, joints)
            write_clip(out / s["page"], template, s, frames, drive, bodies, parents, joints, model)
        clips.append(s)
        print(
            f"{s['skill']:24s} {s['frame_count']:5d} frames   "
            f"{len(s['events']):4d} intervals   {s['status']}"
        )
    result = dict(
        alignment=alignment,
        limits=asdict(limits),
        gate_channels=gate_channels,
        recorded_drives=trace is not None,
        command_margin_deg=rollout.get("command_margin_deg"),
        hand_clearance_mm=rollout.get("hand_clearance_mm"),
        frames=sum(s["frame_count"] for s in clips),
        clips=clips,
    )
    write_index(out, result)
    print(f"Wrote {out / 'index.html'}")
    return any(s["gate_failed"] for s in clips)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("rollout", type=Path)
    parser.add_argument("reference", type=Path)
    parser.add_argument("output", type=Path, help="directory for the offline HTML and JSON report")
    parser.add_argument(
        "--mjcf", type=Path, default=Path("protomotions/data/assets/mjcf/marvin_bot_mini.xml")
    )
    parser.add_argument(
        "--alignment",
        choices=("player", "newton", "time"),
        help="required for unmarked rollouts; see sim/motion/README.md",
    )
    parser.add_argument(
        "--clip", action="append", help="only assess this reference skill (repeatable)"
    )
    parser.add_argument(
        "--fail-on-findings",
        action="store_true",
        help="exit 1 for a selected sustained error or a coverage mismatch",
    )
    parser.add_argument(
        "--gate-channel",
        choices=CHANNELS,
        action="append",
        help="measurement to use for the exit gate (repeatable, default all); report includes all",
    )
    for field in fields(Limits):
        parser.add_argument(
            "--" + field.name.replace("_", "-"),
            type=float,
            default=field.default,
            help=f"review limit (default {field.default:g})",
        )
    args = parser.parse_args()
    try:
        findings = diagnose(args)
    except (ValueError, KeyError, OSError) as exc:
        parser.error(str(exc))
    if findings and args.fail_on_findings:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
