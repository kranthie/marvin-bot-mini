"""Per-frame errors for a robot rollout and its retargeted motion, in model order.

Errors are actual minus reference. Each pose is scored at the corresponding reference
time. The path comparison starts both tracks at the origin in their own initial heading.
Body offsets use the instantaneous pelvis heading, preserving the effects of pitch and roll.
"""

from dataclasses import asdict, dataclass

import numpy as np


@dataclass(frozen=True)
class Limits:
    """Review thresholds, in centimeters, degrees and seconds."""

    height_cm: float = 4.0
    path_cm: float = 8.0
    heading_deg: float = 20.0
    tilt_deg: float = 15.0
    body_cm: float = 6.0
    joint_deg: float = 25.0
    min_duration_s: float = 0.12

    def __post_init__(self):
        for name, value in asdict(self).items():
            if not np.isfinite(value) or value < 0:
                raise ValueError(f"{name} must be finite and nonnegative")


def _poses(clip, bodies, joints):
    pos, rot, angles = (np.asarray(clip[k], dtype=float) for k in ("gts", "grs", "dps"))
    n = len(pos)
    for name, data, shape in [
        ("gts", pos, (n, len(bodies), 3)),
        ("grs", rot, (n, len(bodies), 4)),
        ("dps", angles, (n, len(joints))),
    ]:
        if data.shape != shape or not np.isfinite(data).all():
            raise ValueError(f"{name} must contain finite samples of shape {shape}")
    norm = np.linalg.norm(rot, axis=-1, keepdims=True)
    if np.any(norm < 1e-8):
        frame, body, _ = np.argwhere(norm < 1e-8)[0]
        raise ValueError(f"zero-length {bodies[body]} quaternion at frame {frame}")
    return pos, rot / norm, angles


def _sample_grid(available, dt, ref_count, ref_dt, alignment, motion_length=None):
    """Return sample times, fractional reference indices and complete rollout frame count."""
    duration = (ref_count - 1) * ref_dt
    steps = duration / dt
    if alignment == "player":
        # MotionPlayer resamples with linspace, including both source endpoints. Keep
        # the full clip's spacing even if a recorded replay ends early.
        expected = max(1, round(steps) + 1)
        frame = np.arange(min(available, expected))
        source = frame * ((ref_count - 1) / max(1, expected - 1))
        return frame * dt, source, expected
    if alignment == "newton":
        # Match the evaluator's float32 buffer sizes and its first post-step observation.
        # Packaged durations and sample periods are rounded independently.
        if motion_length is not None:
            if not np.isfinite(motion_length) or motion_length < 0:
                raise ValueError("reference duration must be finite and nonnegative")
            duration = motion_length
        expected = max(1, int(np.floor(np.float32(duration) / np.float32(dt))))
        times = (np.arange(min(available, expected)) + 1) * dt
    elif alignment == "time":
        # Serialized sample periods can differ by a float32 rounding error at the
        # last timestamp. Preserve exact endpoints without rounding a partial step up.
        nearest = round(steps)
        if abs(steps - nearest) <= np.finfo(np.float32).eps * steps:
            steps = nearest
        expected = int(np.floor(steps)) + 1
        times = np.arange(min(available, expected)) * dt
    else:
        raise ValueError("alignment must be player, newton or time")
    return times, np.minimum(times / ref_dt, ref_count - 1), expected


def _slerp(a, b, weight):
    """Interpolate each body's world-space xyzw orientation along the shorter arc."""
    dot = (a * b).sum(axis=-1, keepdims=True)
    b = np.where(dot < 0, -b, b)
    theta = np.arccos(np.clip(np.abs(dot), 0, 1))
    # sinc(t*x)/sinc(x) remains finite at zero, unlike sin(t*x)/sin(x).
    t = weight[:, None, None]
    theta_pi = theta / np.pi
    return ((1 - t) * np.sinc((1 - t) * theta_pi) * a + t * np.sinc(t * theta_pi) * b) / np.sinc(
        theta_pi
    )


def _heading(q):
    x, y, z, w = q.T
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y**2 + z**2))


def _up_in_pelvis(q):
    x, y, z, w = q.T
    return np.column_stack((2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x**2 + y**2)))


def _rotate_xy(v, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.stack((c * v[..., 0] + s * v[..., 1], -s * v[..., 0] + c * v[..., 1]), axis=-1)


def _local_body(pos, heading):
    delta = pos - pos[:, :1, :]
    delta[..., :2] = _rotate_xy(delta[..., :2], heading[:, None])
    return delta


def _score(channel, values, names, limit, unit, dt, min_duration):
    """Measure each named channel separately so unrelated short misses cannot merge."""
    absolute = np.abs(values)
    k, i = np.unravel_index(absolute.argmax(), absolute.shape)
    metric = dict(peak_abs_error=float(absolute[k, i]), name=names[i], frame=int(k), unit=unit)
    events = []
    for col, name in enumerate(names):
        over = absolute[:, col] > limit
        edges = np.diff(over, prepend=False, append=False)
        for first, stop in np.flatnonzero(edges).reshape(-1, 2):
            # Only the span from first to last observed bad pose was actually sampled.
            duration = (stop - first - 1) * dt
            if duration + 1e-8 < min_duration:
                continue
            peak = first + absolute[first:stop, col].argmax()
            events.append(
                dict(
                    channel=channel,
                    name=name,
                    start_frame=int(first),
                    end_frame=int(stop - 1),
                    peak_frame=int(peak),
                    peak_error=float(values[peak, col]),
                    limit=limit,
                    unit=unit,
                    duration_s=float(duration),
                )
            )
    return metric, events


def pelvis_depth(actual_cm, reference_cm, dt):
    """Measure independent minima and continuous holds on the same sampled timeline."""

    def longest(mask):
        edges = np.diff(mask, prepend=False, append=False)
        spans = np.flatnonzero(edges).reshape(-1, 2)
        # Use the elapsed time between observed endpoints, just as for the error events.
        return float(max((stop - start - 1 for start, stop in spans), default=0) * dt)

    bottom = int(reference_cm.argmin())
    depth = float(reference_cm[bottom])
    # A lower-than-target stance (or fall) must not count as holding the requested pose.
    near_target = np.abs(reference_cm - depth) <= 1.0 + 1e-8
    near_actual = np.abs(actual_cm - depth) <= 1.0 + 1e-8
    return dict(
        reference_min_cm=depth,
        reference_min_frame=bottom,
        actual_min_cm=float(actual_cm.min()),
        actual_min_frame=int(actual_cm.argmin()),
        actual_at_reference_min_cm=float(actual_cm[bottom]),
        reference_hold_s=longest(near_target),
        actual_hold_s=longest(near_actual),
        simultaneous_hold_s=longest(near_target & near_actual),
        peak_error_cm=float(np.max(np.abs(reference_cm - actual_cm))),
    )


def follows_depth(depth):
    """Check the entire descent, bottom pose and timing of a deep stance."""
    return (
        abs(depth["actual_min_cm"] - depth["reference_min_cm"]) <= 1.0
        and depth["peak_error_cm"] <= 1.5
        and depth["simultaneous_hold_s"] >= 0.9 * depth["reference_hold_s"]
    )


def analyze_clip(pred, pred_dt, ref, ref_dt, bodies, joints, *, limits=None, alignment="time"):
    """Score one matched pair of clip slices. Return a JSON summary and NumPy frame arrays.

    For repository MuJoCo replays select `player`. For ProtoMotions evaluation snapshots
    select `newton`. The `time` convention samples at k * pred_dt starting at zero.
    Input body order begins with the pelvis. All angles are hinge angles in radians.
    """
    limits = limits if limits is not None else Limits()
    if not np.isfinite([pred_dt, ref_dt]).all() or min(pred_dt, ref_dt) <= 0:
        raise ValueError("motion time steps must be finite and positive")
    if not len(bodies) or not len(joints):
        raise ValueError("body and joint names are required")
    actual, actual_q, actual_j = _poses(pred, bodies, joints)
    reference, reference_q, reference_j = _poses(ref, bodies, joints)
    if not len(actual) or not len(reference):
        raise ValueError("zero recorded frames in rollout or reference")
    times, source, expected = _sample_grid(
        len(actual), pred_dt, len(reference), ref_dt, alignment, ref.get("motion_length")
    )
    n = len(times)
    i = source.astype(int)
    j = np.minimum(i + 1, len(reference) - 1)
    w = source - i
    pos = 100 * (reference[i] + w[:, None, None] * (reference[j] - reference[i]))
    q = _slerp(reference_q[i], reference_q[j], w)
    angles = np.rad2deg(reference_j[i] + w[:, None] * (reference_j[j] - reference_j[i]))
    a_pos = 100 * actual[:n]
    a_q = actual_q[:n]
    a_angles = np.rad2deg(actual_j[:n])
    actual_yaw, ref_yaw = _heading(a_q[:, 0]), _heading(q[:, 0])
    yaw_delta = actual_yaw - ref_yaw
    up_dot = (_up_in_pelvis(a_q[:, 0]) * _up_in_pelvis(q[:, 0])).sum(axis=1)
    root = a_pos[:, 0] - pos[:, 0]
    path_error = _rotate_xy(a_pos[:, 0, :2] - a_pos[0, 0, :2], actual_yaw[0]) - _rotate_xy(
        pos[:, 0, :2] - pos[0, 0, :2], ref_yaw[0]
    )
    body = _local_body(a_pos, actual_yaw) - _local_body(pos, ref_yaw)
    heading = np.rad2deg(np.arctan2(np.sin(yaw_delta), np.cos(yaw_delta)))
    tilt = np.rad2deg(np.arccos(np.clip(up_dot, -1, 1)))
    joint = a_angles - angles
    frames = dict(
        frame=np.arange(n),
        time_s=times,
        reference_frame=source,
        reference_root_cm=pos[:, 0],
        actual_root_cm=a_pos[:, 0],
        root_error_cm=root,
        root_path_error_cm=path_error,
        heading_error_deg=heading,
        tilt_error_deg=tilt,
        reference_body_cm=pos,
        actual_body_cm=a_pos,
        reference_body_xyzw=q,
        actual_body_xyzw=a_q,
        body_local_error_cm=body,
        reference_joint_deg=angles,
        actual_joint_deg=a_angles,
        joint_error_deg=joint,
    )
    metrics, events = {}, []
    pelvis = bodies[:1]
    for channel, values, names, limit, unit in [
        ("height", root[:, 2:3], pelvis, limits.height_cm, "cm"),
        ("path", np.linalg.norm(path_error, axis=1)[:, None], pelvis, limits.path_cm, "cm"),
        ("heading", heading[:, None], pelvis, limits.heading_deg, "deg"),
        ("tilt", tilt[:, None], pelvis, limits.tilt_deg, "deg"),
        ("body", np.linalg.norm(body, axis=2), bodies, limits.body_cm, "cm"),
        ("joint", joint, joints, limits.joint_deg, "deg"),
    ]:
        metrics[channel], intervals = _score(
            channel, values, names, limit, unit, pred_dt, limits.min_duration_s
        )
        events.extend(intervals)
    events.sort(key=lambda e: (e["start_frame"], e["channel"], e["name"]))
    for event in events:
        for point in ("start", "peak", "end"):
            row = event[f"{point}_frame"]
            event[f"{point}_time_s"] = float(times[row])
            event[f"{point}_reference_frame"] = float(source[row])
    summary = dict(
        complete=len(actual) >= expected,
        frame_count=n,
        reference_frame_count=len(reference),
        expected_frame_count=expected,
        unscored_tail_frames=len(actual) - n,
        coverage_fraction=n / expected,
        events=events,
        metrics=metrics,
        pelvis_depth=pelvis_depth(a_pos[:, 0, 2], pos[:, 0, 2], pred_dt),
    )
    return summary, frames
