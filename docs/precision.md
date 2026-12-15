# Precision replay experiments

Use `--precision` to compare the same v8b weights with additional assistance.
In the nominal 30-skill replay, the [frame inspector](../sim/motion/README.md#inspecting-tracking-frame-by-frame)
flagged **240 sustained intervals in 13 clips**, down from **668 in 27**.
The nominal squat finished its descent 1.8 mm above the target minimum and
pick-up 0.8 mm above. Neither had a sustained finding in any test below.
The [gallery](skills.md) still uses the default controller.

## Run the comparison

Use the [replay environment](../sim/motion/README.md) with the ONNX file and
its YAML side by side. Set `W` to the motion directory, `PROTO` to the
ProtoMotions checkout and `P` to its Python executable. Run the entire
library in its original order to preserve the simulated noise sequence.
Generate the ignored CAD meshes on a fresh checkout or after a frame change.

```bash
python -m cad.build
python tools/check_motion.py "$W/onnx/unified_pipeline.onnx" "$W/mini_motions.pt" \
  outputs/motion-precision --proto "$PROTO" --python "$P" --precision
```

Choose a fresh output directory for each run. Omit `--precision` for the
baseline. Add `--odometry imu --voltage 10.5 --delay-ms 20 --seed 1` for the
low-supply sensor trial. The high-supply run uses `--voltage 12.6 --delay-ms 5
--seed 2`. The simulator rounds the delay to 4 ms.

Open `review/index.html` to step through the first flagged interval for each
clip. Check `result.json` for pass status and `poses/quality.json` for load,
drift, falls and depth. The command checks the pose sampling rate and count,
peak horizontal travel error (20 cm), selected CAD gaps, complete scoring
and all six frame checks for deep stances. Add `--strict`
to fail for any flagged clip. **Every row still fails that stricter test.**

## Full-library results

Each row covers 30 skills with the covers installed, sampled at 500 Hz.
Gaps are the minimum for the selected hand, installed thigh and opposing
foot pairs in mm. Drift measures error in the estimated horizontal position
against the simulator. It is separate from following the reference path.

| Targets | Pose source | V / delay / seed | Intervals | Flagged clips | Hand | Thigh | Foot | Peak drift |
|---|---|---|---:|---:|---:|---:|---:|---:|
| Original | Simulator | 11.1 / 10 ms / 0 | 240 | 13 | 8.08 | 4.50 | 4.57 | — |
| Original | Simulator | 10.5 / 20 ms / 1 | 362 | 14 | 9.29 | 4.21 | 5.01 | — |
| Original | Simulator | 12.6 / 4 ms / 2 | 275 | 14 | 7.01 | 4.86 | 7.09 | — |
| Original | IMU | 11.1 / 10 ms / 0 | 240 | 13 | 8.02 | 4.62 | 5.84 | 70.3 mm |
| Original | IMU | 10.5 / 20 ms / 1 | 363 | 14 | 9.28 | 4.04 | 3.94 | 87.4 mm |
| Original | IMU | 12.6 / 4 ms / 2 | 267 | 14 | 7.15 | 4.73 | 5.70 | 74.1 mm |
| Rebuilt | Simulator | 11.1 / 10 ms / 0 | 268 | 13 | 7.69 | 6.67 | 8.87 | — |

All 210 replays stayed upright and met the load and 2 mm clearance checks.
Individual joints still ran up to 0.46° past a nominal limit. The rebuilt
left sidestep cleared the foot check. Feedback reduced peak horizontal path
error from 24.83 to 15.14 cm. The largest path error across all seven runs
was 16.24 cm on the rebuilt carry walk. In the original start-stop walk, it rose from 4.35
to 8.04 cm. These are reasons to keep this mode experimental.

## How the controller chooses a correction

- **Planted gestures.** The [stance planner](../sim/motion/deep_tracking.py)
  selects from the recorded pelvis and feet without looking up skill names.
  In addition to the deep bends, 15 original gestures qualified. Each foot
  stays between 20 and 44 mm high and varies by less than 8 mm vertically.
  Horizontal movement stays below 50 mm per foot and 90 mm at the pelvis.
  The foot separation vector changes by less than 80 mm. The controller fits
  both feet and uses the analytical servo planner for these gestures.
- **Head turns.** Limit the fitted neck yaw trajectory to 88% of available
  speed using forward and backward passes. In `look_around` the motor still
  reaches its PWM limit throughout the first flagged turn. At frame 25
  (0.50 s), yaw lags by 34.2°. A slower reference turn needs testing.
- **Travel.** Blend the reference into selected upper-body commands with
  40 ms smoothing. The weights are 35% for shoulder pitch, shoulder yaw and
  elbow, 24% for shoulder roll, 70% for wrist, 65% for neck and 90% for grip.
  Leave arm commands to the policy for close sidesteps, negligible foot lift
  and sustained two-arm carries. Above 25 mm horizontal path error, gradually
  reduce the weights to a third to preserve balance. Fixed weights let the
  start-stop error reach 11.93 cm.
- **Pose estimate.** Weight supporting sole corners over a 1 mm height
  scale instead of 3 mm. Across the three IMU runs, maximum drift fell from
  [14.0 cm](skills.md) to 8.7 cm. Long sequences and changing terrain remain
  untested.

## Sidestep clearance

During the rebuilt left sidestep, the target feet pass one ahead of the other.
With the simulated servos under load, the feet close sideways before they have
enough fore-and-aft separation. In the nominal assisted replay, 65 of 4,731
physics samples fell below 2 mm. The left sole first touched the right toe
cover at sample 3,460 (6.92 s). The original target cleared by 7.61 mm in the
same conditions.

The opt-in [foot controller](../sim/motion/foot_clearance.py) checks the target
in the pelvis's initial heading. It selects a sidestep when sideways travel is
at least 20 cm and twice the forward or backward travel, the final heading is
within 45° of the start, and the projected foot separation drops below one
60 mm sole width. Only the two sidesteps qualified in each 30-clip library.

To keep room between the feet before the mesh forecast detects danger, the
controller biases the sum of the two hip roll commands toward a minimum of 1.5°.
It adds the same outward correction to each hip, capped at 2.5° per hip, to
preserve the requested weight shift. Each hip uses the larger of this correction
and the existing outward mesh correction. Default assisted replay is unchanged.

The rebuilt left sidestep travels about 64 cm. With just the clearance
correction the pelvis fell 24.83 cm behind the target at its worst. The
controller now projects the estimated torso error along the direction of
travel. When lag exceeds 10 cm it increases the trailing leg's outward
push by up to 4° and adjusts hip pitch by up to 1.5° in opposite directions
to limit yaw. This correction ramps up over 4 cm and scales with the sum
of the roll commands from 0° to 12°. It leaves closed legs, overshoot and
perpendicular error alone. The usual command limits and clearance checks
still apply.

| Nominal rebuilt left | Peak pelvis path error | Peak heading error | Closest foot gap | Flagged intervals |
|---|---:|---:|---:|---:|
| Clearance correction alone | 24.83 cm | 25.0° | 7.54 mm | 38 |
| With travel feedback | 15.14 cm | 20.2° | 8.87 mm | 36 |

The remaining path error still exceeds the 8 cm review threshold. The
smallest foot gap in the original right IMU trial at 10.5 V narrowed from
4.46 to 3.94 mm, so the separate clearance test remains important.

### Minimum printed foot gap in simulation

The table gives the closest gap in mm across 16 pairs of opposing foot frames,
soles, toe and heel covers. The [CAD check](../cad/check_rollout_clearance.py)
sampled every 2 ms. Each column uses the full library's noise sequence at the
indicated voltage, applied delay and seed. A requested 5 ms rounded to 4 ms.
The IMU runs used the 1 mm support weighting scale for foot odometry.

| Targets and direction | Pose source | 11.1 V, 10 ms, seed 0 | 10.5 V, 20 ms, seed 1 | 12.6 V, 4 ms, seed 2 |
|---|---|---:|---:|---:|
| Original left | Simulator | ≥10 | ≥10 | ≥10 |
| Original left | IMU | ≥10 | ≥10 | ≥10 |
| Original right | Simulator | 4.57 | 5.01 | 7.09 |
| Original right | IMU | 5.84 | 3.94 | 5.70 |
| Rebuilt left | Simulator | 8.87 | ≥10 | ≥10 |
| Rebuilt left | IMU | ≥10 | ≥10 | ≥10 |
| Rebuilt right | Simulator | ≥10 | ≥10 | ≥10 |
| Rebuilt right | IMU | ≥10 | ≥10 | ≥10 |

All 113,544 samples across these 24 runs cleared 2 mm. The closest pair was
the left heel cover and right sole. Maximum body tracking error relative to
the pelvis reached 145 mm, peak joint RMS torque reached 52.3% of rated
and the longest torque burst was 26 ms.

### Repeat the stress case

At 12.6 V with seed 14, the right hip roll motor previously exceeded the
torque threshold for 60 ms. With travel feedback the longest burst on
any joint was 22 ms, within the [50 ms allowance](../description/robot.yaml).
Across the 12 rebuilt left IMU trials using seed groups 3–5, 6–8, 9–11
and 12–14 at the same three operating points, the longest burst was 24 ms.
The minimum foot gap was 8.71 mm and peak path error reached 18.13 cm.

After fixing the gains, another 30 IMU trials used seeds 15–29 on the
rebuilt left and original right sidesteps, cycling the same three operating
points. All passed the balance, torque and clearance tests. The longest
burst was 34 ms and the closest foot gap was 4.54 mm. Physical clearance,
sole slip and servo response still need bench validation.

From the repository root, set `REBUILT` to the absolute path of the rebuilt
motion library and use absolute paths for the environment above. Choose
a fresh output directory.

```bash
repo="$PWD"
out="$repo/outputs/side-left-seed14"
mkdir -p "$out"
(
  cd "$PROTO" && "$P" "$repo/sim/motion/replay_mujoco.py" \
    "$W/onnx/unified_pipeline.onnx" "$REBUILT" "$out/run.pt" \
    --assist --precision --covers --record-drives --physics-poses "$out/poses" \
    --odometry imu --voltage 12.6 --delay-ms 5 --seed 14 --clips 18 --library-noise
)
python -m cad.check_rollout_clearance --feet --min-gap-mm 2 "$out"/poses/*.npz
```

`--library-noise` skips the random draws for the earlier clips in the
packaged library. The IMU already uses a separate seed per clip. At nominal
settings, replaying `--clips 18 3 --library-noise` produced byte-identical
pose files for both sidesteps compared with running the full library.
Omit the flag to start the noise sequence with the first requested clip.
