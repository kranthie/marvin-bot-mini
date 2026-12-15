# Motion pipeline: human motion to a Marvin Bot Mini tracking policy

> The [gallery](../../docs/skills.md) uses the original targets and the
> [assisted replay](#assisted-replay-on-reframe) on the covered Reframe. The learned
> v8b tracker drives 28 motions. A stance controller drives the squat and pick-up.

Marvin Bot's motion pipeline ([its README](https://github.com/kranthie/marvin-bot/blob/main/sim/motion/README.md)
explains every step and why), run on the mini. The same 25 human motions generated with Kimodo
(locomotion, sidesteps, turns, a jog, a march, a kick, squatting and picking up, a bow, a dance
and arm gestures), and five of its own for the wrists and pincers (pouring, drinking, a door
knob, a light bulb, handing over), are retargeted to the mini's size, and one BeyondMimic-style
tracking policy learns to follow all of them in ProtoMotions. A new skill is then a new clip, not new reward code.
The [skills page](../../docs/skills.md) shows the human source, robot target and simulated replay side by side.

| Step | Tool | Here |
|---|---|---|
| Motions | [Kimodo](https://github.com/nv-tlabs/kimodo) text to motion, with a root path per clip | `generate_kimodo.py` (Marvin Bot's, unchanged) |
| Keypoints | ProtoMotions' `convert_soma23_npz_to_proto.py`, `extract_retargeting_input_keypoints_from_packaged_motionlib.py` | |
| Retarget | ProtoMotions' PyRoki retargeter | `retarget_mini.py` |
| Neck | the human's head orientation | `add_head_motion.py` |
| Wrists, grip | the human's hand twist; a grip schedule per clip | `add_hand_motion.py` |
| Servo fit | every joint inside its range and under its servo's speed; each clip from standing | `fit_servos.py` |
| Balance | the centre of mass kept over the feet in still, two-footed frames | `fix_balance.py` |
| Convert, package | ProtoMotions' `convert_pyroki_retargeted_robot_motions_to_proto.py`, `motion_lib.py` | `fix_sole_height.py`, `weight_motions.py` (how often each clip is drawn) |
| Track | [ProtoMotions](https://github.com/NVlabs/ProtoMotions) on Newton, BeyondMimic-style rewards | `setup_protomotions.py`, `check_tracking.py` |
| Check | each reference frame against the joints, the floor and the servos; the tracker in MuJoCo on the servo model | `check_feasibility.py`, `replay_mujoco.py` |
| Clips | original SOMA motion in MuJoCo beside the robot target and replay path traced in Isaac Sim | `render_tracking.py`, `tools/render_isaac.py`, `render_showcase.py` |

## What changes for the mini

Everything that is not robot-specific is Marvin Bot's (the tracker's rewards, its terminations,
the contact penalty, the root paths, the head and sole fixes). What changes:

- **Scale.** `retarget_mini.py` scales the human keypoints to the mini: the legs by 0.28 (its
  0.24 m straight leg over the source's 0.853 m), the shoulders 0.37 as wide (its 0.19 m shoulder
  span over the source's 0.51 m) and the arms by 0.33 about each shoulder (its 0.18 m
  reach to the wrist). The shoulder height scale is 0.42 on Reframe, up from 0.39 on the
  original Mini. The forward correction now includes the waist offset. It is 1.64 cm
  on Reframe, down from 2.44 cm on the original Mini. Scaled down, the human's feet end up
  about 5 cm apart against the mini's 9 cm hips, so the feet move out 2 cm each and the knees 1 cm.
  Marvin Bot's figures are 0.69, 0.62, 0.79 and 6.5 cm. The speeds scale with the size, so a
  1.2 m/s human walk becomes about 0.34 m/s.
- **Hands.** The retargeter matches the human's wrist to the mini's wrist (the wrist servo's
  output face), and the tracking model carries a 1 g body there on the palm, which the tracker
  scores (its position and, as it turns with the wrist, its orientation) and the checks measure
  as the hand. The shoulder and elbow angles are left out of the joint-angle term, as on Marvin
  Bot; the wrists and pincers are scored by it.
- **Wrists and grip.** No keypoint fixes a wrist's turn or a grip, so the retargeter holds them and
  `add_hand_motion.py` sets them: each wrist from the person's hand twist against the forearm,
  less its idle average; the pincer from a schedule per clip (Kimodo's hands never open or close):
  open on the way to an object, closed on it while held, open to let go. Five clips were added for
  them (`generate_kimodo.py`'s wrist group): pouring, drinking, turning a door knob, screwing in
  a light bulb overhead and handing something over.
- **Balance.** The retarget matches the keypoints within the joint ranges, not the robot's
  balance. At the bottom of the squat and the pick-up, with the ankle and hip at their limits (45°
  and 120°), the retargeted pose had the centre of mass 5.3-5.6 cm ahead of the middle of the
  soles, at the toes, and the trackers stopped those clips 12 cm high. `fix_balance.py` moves the
  pelvis back and tilts it, legs re-posed with the feet held, wherever both feet are down and still
  and the centre of mass is more than 1.5 cm fore or aft of the soles' middle, and keeps the
  stance feet at their standing height (the retarget sank them 3.4 cm into the floor at the
  squat's bottom): the squat's and pick-up's worst frames now 1.6-1.7 cm from the soles' middle,
  the feet within 0.3 cm of level. Walking is left as it is.
- **What the robot can do.** `check_feasibility.py` checks every reference frame: the joint
  ranges, self-contact, the feet on the floor, whether the floor can balance it (inverse
  dynamics, the contact forces in a friction cone), and each joint's torque and speed against its
  servo. It found the references putting the hands through the head and the chest and the feet
  through each other, the shoulder twist at its end in half the two-hand wave, and the neck at its
  look-down end in the side steps and turns. The retarget now keeps the head, trunk and legs out
  of the arms' way and the legs out of each other's, holds every joint 0.05 rad inside its range,
  and limits each to 70% of its servo's no-load speed on an empty pack; `fit_servos.py` does the
  same for the neck, wrists and pincers set afterwards, and starts each clip from the standing
  pose (0.5 s still, 1 s moving into the clip's first pose, the legs solved to keep the feet where
  the first frame has them). The two-hand wave began with both
  arms overhead, and the tracker dropped them on its first step.
- **Servos.** ProtoMotions drives joints with its built-in PD. At small errors the servo model
  (`sim/servo_model.py`) is a PD too: stiffness kt × firmware_kp × error_gain × v / R (25 N·m/rad
  for an STS3250, 15 for an STS3215 at 11.1 V), damping kt² / R (0.62 N·m·s/rad) and
  armature 0.02 kg·m². `setup_protomotions.py` scales stall torque and no-load speed by
  the voltage ratio and the configured limits (30% for the neck and 60% for the grippers
  on Reframe). BeyondMimic's
  action scale (0.25 × effort / stiffness) would then be 0.046 rad; Marvin Bot softened its gains
  to raise it, but the servo's stiffness is its firmware's, so here the action scale is raised to
  0.4 rad instead and the gains are left as they are. Each training robot gets its own servos:
  `setup_protomotions.py` adds a Newton simulator that scales each joint's stiffness and damping
  by the servo model's motor constant, winding resistance and firmware gain spread (±10% each)
  and the pack voltage (10.5-12.6 V), as the Isaac Lab tasks do.
- **Servo load.** A penalty on each joint's torque beyond half its servo's rated torque (the
  joint PD's torque, worked out from the target, since the simulator's built-in PD does not
  report it). Without it the first tracker pressed the legs together, both hip rolls held 10°
  past where they stood, 4.4 N·m each standing still: near stall and 2.8 times rated, which
  would overheat them in minutes. Nothing in BeyondMimic's rewards sees torque, and a stiff
  stance costs nothing in simulation.
- **The MuJoCo check** (`replay_mujoco.py`) drives each joint with the full servo model (the duty
  cycle saturating at large errors, the back-EMF, the pack voltage, a command delay), which the
  PD in training only approximates.

## Environments

As for Marvin Bot: one parent folder outside this repo with the ProtoMotions, PyRoki and Kimodo
checkouts, three Python environments and a work folder; Kimodo's text encoder is gated (Meta
Llama 3 8B Instruct). The pipeline was run on ProtoMotions
`f69fdcaabff31846b4d2247207417b57dc788828`, PyRoki `388e43e1fc0d0ee382968d3dd72970fd62a0450c`
and Kimodo `e1c219c99b4b94ba48be1fb6a1cbc64ecee4c954`; the setup commands are in
[Marvin Bot's README](https://github.com/kranthie/marvin-bot/blob/main/sim/motion/README.md#environments).
`setup_protomotions.py` edits the ProtoMotions checkout (it adds six generated files and
registers `marvin_bot_mini` in `robot_configs/factory.py`), so rerun it after updating
ProtoMotions or the description. When changing frames, rebuild the robot targets
and motion library in a fresh work folder. Keep the existing library with its
original checkpoints for regression tests.

## Steps

From the ProtoMotions checkout (`P=../venvs/proto/bin/python; R=../venvs/pyroki/bin/python`;
`$M` is this repo, `$W` the work folder):

```bash
../venvs/kimodo/bin/python $M/sim/motion/generate_kimodo.py $W/npz locomotion skills wrist
$P $M/sim/motion/setup_protomotions.py .
$P data/scripts/convert_soma23_npz_to_proto.py --input-dir $W/npz --output-dir $W/soma \
    --input-fps 30 --output-fps 30 --ignore-motion-filter
$P protomotions/components/motion_lib.py --motion-path $W/soma --output-file $W/soma.pt
$P data/scripts/extract_retargeting_input_keypoints_from_packaged_motionlib.py $W/soma.pt \
    --output-path $W/keypoints --skeleton-format soma --start-idx 0 --skip-freq 1
for f in $W/keypoints/*.npy; do   # six at a time: each takes several GB
  while [ "$(jobs -r | wc -l)" -ge 6 ]; do wait -n; done
  d=$W/keypoints_split/$(basename $f .npy); mkdir -p $d; cp $f $d/
  ( $R $M/sim/motion/retarget_mini.py --protomotions . --keypoints-folder-path $d \
      --output-dir $W/retargeted --source-type soma --no-visualize &&
    $R $M/sim/motion/retarget_mini.py --protomotions . --keypoints-folder-path $d \
      --output-dir $W/retargeted --source-type soma --no-visualize \
      --save-contacts-only --contacts-dir $W/contacts ) &
done; wait
$P $M/sim/motion/add_head_motion.py $W/npz $W/retargeted \
    protomotions/data/assets/urdf/for_retargeting/marvin_bot_mini.urdf
$P $M/sim/motion/add_hand_motion.py $W/npz $W/retargeted \
    protomotions/data/assets/urdf/for_retargeting/marvin_bot_mini.urdf
$P $M/sim/motion/fit_servos.py . $W/retargeted $W/contacts \
    --shoulder-pitch-deg bow right 1.5   # edits in place: run once
$P $M/sim/motion/setup_protomotions.py . --covers   # the mass with the shells, to balance and train on
$P $M/sim/motion/fix_balance.py . $W/retargeted
$P data/scripts/convert_pyroki_retargeted_robot_motions_to_proto.py \
    --retargeted-motion-dir $W/retargeted --output-dir $W/proto --robot-type marvin_bot_mini \
    --contact-labels-dir $W/contacts --apply-motion-filter --force-remake
$P $M/sim/motion/fix_sole_height.py . $W/proto --stationary squat pick_up
$P protomotions/components/motion_lib.py --motion-path $W/proto --output-file $W/mini_motions.pt
$P $M/sim/motion/weight_motions.py $W/mini_motions.pt squat=4 pick_up=4 wave_both=3
$P $M/sim/motion/check_feasibility.py $W/mini_motions.pt   # per clip; --clip <name> for frames
$P protomotions/train_agent.py --robot-name marvin_bot_mini --simulator newton \
    --experiment-path examples/experiments/mimic/mlp_bm_marvin_bot_mini.py \
    --experiment-name mini_track --motion-file $W/mini_motions.pt \
    --num-envs 16384 --batch-size 65536 --headless
$P $M/sim/motion/check_tracking.py \
    results/mini_track/results/predicted_motion_lib_epoch_<N>.pt $W/mini_motions.pt
```

Then run the MuJoCo check and render the clips. Install `onnx`, `onnxruntime` and
`scipy` in the ProtoMotions environment. For the original unassisted policy comparison,
omit `--assist` and save to a separate output directory.

```bash
$P deployment/export_bm_tracker_onnx.py --checkpoint results/mini_track/last.ckpt --output $W/onnx
(cd "$M" && .venv/bin/python -m cad.build)
$P "$M/sim/motion/replay_mujoco.py" "$W/onnx/unified_pipeline.onnx" "$W/mini_motions.pt" "$W/mujoco.pt" \
    --covers --assist --record-drives --physics-poses "$W/physics"
$P "$M/sim/motion/diagnose_tracking.py" "$W/mujoco.pt" "$W/mini_motions.pt" "$W/review"
$P $M/sim/motion/check_tracking.py $W/mujoco.pt $W/mini_motions.pt
$P $M/sim/motion/render_tracking.py export $W/mujoco.pt $W/mini_motions.pt $W/v.npz   # the clips show the MuJoCo replay
cd "$M"
# Repo environment with sim and cad extras. Check the actual physics poses before rendering.
python -m cad.check_rollout_clearance --feet --min-gap-mm 2 "$W"/physics/*.npz
python sim/motion/render_tracking.py score "$W/v.npz"
python sim/motion/render_tracking.py scene "$W/v.npz" "$W/scenes" --two-colour
# In the Isaac Lab environment (sim/isaaclab/README.md), render both poses at the same scale.
python tools/render_isaac.py "$W/scenes" "$W/pairs" --batch --compare --size 640x384 --scale 1 --spp 96
# In the repo environment with the sim and cad extras. KIMODO is the Kimodo checkout.
MUJOCO_GL=egl python sim/motion/render_showcase.py "$W" "$W/scenes" "$W/pairs" "$W/showcase" \
    --skin "$KIMODO/kimodo/assets/skeletons/somaskel77/skin_standard.npz"
MUJOCO_GL=egl python sim/motion/render_tracking.py render $W/v.npz <dir>   # or in MuJoCo, no Isaac Sim
```

Use a separate work directory per target library. Review the staged clips in
`$W/showcase` before copying them to `docs/media/skills/`. The `score` command evaluates
both poses on the current geometry. The training report compares with stored Cartesian
targets, which can differ after a skeleton change. See [how to read the results](../../docs/skills.md#reading-the-results).

The human clips were checked before Marvin Bot was trained on them (`check_clips.py human`; all 25
pass); `check_clips.py robot` reruns the skill checks on the mini's references.

### Assisted replay on Reframe

The gallery uses the original 30-clip motion library, v8b ONNX export, covered model,
11.1 V, 10 ms delay, noise scale 0.5 and seed 0. Run the full library in its original
order to reproduce the sensor noise sequence. Choose a fresh physics output directory
for each run. The controller uses the reference at 50 Hz and the servos run at 500 Hz.
For other exports, the policy period must span a whole number of physics steps.
Replay and the pose check reject a fractional step to keep timestamps aligned.

For an existing ONNX export, [check the entire library](../../tools/check_motion.py)
in one command. Run from the repository root with the `cad` and `sim` extras.
`PROTO` points to the ProtoMotions checkout and `P` to its Python executable.
Use fresh output directories. Keep the ONNX file beside its YAML metadata.
Generate the ignored meshes before the first replay and after any CAD change.

```bash
python -m cad.build
python tools/check_motion.py "$W/onnx/unified_pipeline.onnx" "$W/mini_motions.pt" \
    outputs/motion-check --proto "$PROTO" --python "$P"
```

Read `result.json` first, then open `review/index.html` and inspect
`poses/quality.json`. A failure in replay, missing or incomplete scoring, a
gap under 2 mm, a peak horizontal travel error over 20 cm, or sustained frame
findings in **any automatically selected deep stance** fails the command.
The travel check compares pelvis displacement in each initial heading. The
replay's body error is relative to the pelvis and can miss a lost step.
The JSON report lists each clip's travel peak, minimum gaps and counts
below threshold. A lower-bound flag means no pair came inside the CAD
search radius. Other frame findings are listed for review.
Use `--strict` to require all six channels to clear in every motion. The
published library currently fails that stricter test in 27 clips. Add
`--odometry imu --voltage 10.5 --delay-ms 20 --seed 1` for the low-supply case.

Try [`--precision`](../../docs/precision.md) in a separate run to fit planted
gestures, assist arm motion while travelling and protect close sidesteps.
The nominal strict test then flags 13 clips. Inspect horizontal path error
alongside the frame count. This option leaves the trained weights unchanged.

- **Arm clearance.** A second MuJoCo model carries the covered print meshes. At each
  control step it projects the measured joint positions through the bus delay and
  partway toward the next goal. Within 12 mm of a selected surface, it uses the
  closest points on the convex hulls to steer shoulder pitch, roll, yaw and elbow
  away from the hip. The change is bounded to 0.15 rad per joint. Joint and coupled
  shoulder limits apply before and after steering. Use `--hand-clearance-mm 12`
  without `--assist` to test this correction alone.
- **Foot clearance.** The same projected pose predicts separation between the
  printed left and right soles, toe and heel covers and frames. Inside 10 mm,
  steer both hips apart by up to 1.5° each. Brake roll commands near the ankle
  stops using measured position, velocity and bus delay. Inspect actual joint
  ranges and gaps even when the commands stay within limits.
- **Deep stance.** Selection uses the reference’s pelvis drop, knee flexion and foot
  motion. No clip names or frame numbers are required. For a deep bend that starts
  and ends upright with both feet down, leg inverse kinematics fits flat feet to
  their initial placement. If that moves a joint more than 22° from the bounded
  reference, scale all six corrections on that leg together. This trades some
  foot rotation for a closer hip fit. Inverse dynamics estimates motor effort. The commands
  compensate for the bus delay and servo response. Pelvis pitch and pitch rate feed
  back to both ankles. The planner operates on a copy of the reference. Only servo
  goals enter the live simulation, with the usual voltage, lag, noise and contacts.
  The reference can slide relative to the floor, so world position still needs review.
- **Pass checks.** Assisted replay checks the existing fall and body-error limits,
  RMS torque against rated torque and burst duration and duty against
  `description/robot.yaml`. For deep stance, require the minimum pelvis height
  within 10 mm of target, at most 15 mm height error at any frame, and at least
  90% of the longest target hold. A hold counts only while both pelvis heights are
  within 10 mm of the target minimum. Other motions still need task-specific checks.
- **Independent geometry check.** The 12 mm steering threshold is a prediction.
  `cad.check_rollout_clearance` checks the resulting poses, including the initial pose
  and every 2 ms step. It measures the printed hand and forearm pairs against their
  own side of the robot and the installed thighs against the torso. Add `--feet`
  to include the 16 opposing printed foot pairs. It skips an exact
  solid query only when bounding boxes or a bound on surface motion prove the answer.
  The scan reports minima up to 10 mm and exits with an error for any gap below 2 mm
  by default. The geometry check is separate because it needs the CAD environment.

The [frame inspector](#inspecting-tracking-frame-by-frame) labels the controller for
each clip. With `--record-drives`, compare the raw policy prediction, request before
limiting, issued command, delayed command and measured angle. During deep stance the
policy observes the assisted trajectory. For an independent learned baseline, rerun
without assistance.

To check both published deep clips against all six review channels, run this from
the ProtoMotions checkout with the same files used in the replay.

```bash
"$P" "$M/sim/motion/diagnose_tracking.py" "$W/mujoco.pt" "$W/mini_motions.pt" "$W/depth" \
    --clip squat --clip pick_up --fail-on-findings
```

### Fitting and sampling deep poses on Reframe

The experimental library used the 30 existing SOMA keypoint files and PyRoki with JAX
0.12.0.1 and its matching CUDA 12 plugin. For GPU retargeting, replace the parallel
CPU loop above with the two invocations below. The CPU backend handles solver
callbacks. Check the fitted clips again when changing solvers or hardware.

```bash
JAX_PLATFORMS=cuda,cpu XLA_PYTHON_CLIENT_PREALLOCATE=false \
    "$R" "$M/sim/motion/retarget_mini.py" --protomotions . --keypoints-folder-path "$W/keypoints" \
    --output-dir "$W/retargeted" --source-type soma --no-visualize
"$R" "$M/sim/motion/retarget_mini.py" --protomotions . --keypoints-folder-path "$W/keypoints" \
    --output-dir "$W/retargeted" --source-type soma --no-visualize \
    --save-contacts-only --contacts-dir "$W/contacts"
```

The raw Reframe bow brought the right palm and hand cover into the thigh cover.
The `--shoulder-pitch-deg bow right 1.5` option adds 1.5° before fitting joint limits,
coupling, speed and the entry from standing. The minimum installed hand clearance
on that fitted bow was 2.58 mm at frame 131. Omit the option for libraries without
this clip. Check the final angles after balancing from the Mini checkout with the
CAD and simulation extras installed.

```bash
(cd "$M" && .venv/bin/python -m cad.check_hand_clearance --min-gap-mm 2 \
    "$W"/retargeted/*_retargeted.npz)
```

Run the sole adjustment once on newly converted motions. Only list clips under
`--stationary` if both feet should stay planted throughout. For the squat and pick-up,
the feet drifted together by several centimeters. The correction translates every body
by the same amount in the floor plane and updates velocities, preserving the joint angles,
height and timing. It rejects lifts over 5 mm, more than 4 cm of common drift and more than
1 cm of remaining foot travel. It can restore an internal contact gap of at most 0.12 s
when the lowest sole corner stays within 1 mm of the floor. Omit the option for walking
or stepping motions.

Check balance, contact labels and servo loads on the complete reference library before
adding extra samples. To train more often on the lowest poses, create a separate file
after weighting the original clips.

```bash
$P "$M/sim/motion/depth_windows.py" "$W/mini_motions.pt" "$W/train.pt" \
    --clips squat pick_up --band-cm 1 --min-hold-s 0.12 --padding-s 0.75 --weight 4
```

This keeps the full clips and appends copies of each sustained low interval, including its
approach and recovery. Intervals within 1 cm of the clip's lowest pelvis height must last
at least 0.12 s. The tool adds 0.75 s on each side where available, merges overlapping
windows and divides the extra weight equally among the windows of each skill. File names
include the inclusive source frame range. The output path must be new.

For an experiment, use a fresh experiment name and `--motion-file "$W/train.pt"` in the
training command above. Pair its Newton evaluation with `train.pt`. Replay the exported
policy against the original `mini_motions.pt` so the additional short windows cannot inflate
the full-skill scores. Compare depth, hold time and servo loads on the same full clips
before and after training.

### Experimental Reframe training comparison

Keep the gallery baseline and its matching reference library. The rebuilt targets
and the following trial are experimental. In the new library, the squat and pick-up
pass the reference balance, joint speed and available torque checks over all 570
frames. Movement checks still flag eight references, including the pick-up's hand
height. Walking and jogging still have support and foot-contact warnings.

Use a separate experiment directory and keep the original checkpoint and ONNX
export. Set `START` to the original v8b `last.ckpt` and `BASE` to its
`unified_pipeline.onnx`. With the covered Reframe MJCF installed in the ProtoMotions
checkout, run a small Newton trial. The actor learning rate is a quarter of the original
rate to limit changes during this comparison.

```bash
RUN=mini_reframe_40
$P protomotions/train_agent.py --robot-name marvin_bot_mini --simulator newton \
    --experiment-path examples/experiments/mimic/mlp_bm_marvin_bot_mini.py \
    --experiment-name "$RUN" --motion-file "$W/train.pt" --checkpoint "$START" \
    --num-envs 2048 --batch-size 8192 --headless --training-max-iterations 40 \
    --overrides agent.model.actor_optimizer.lr=0.000005
mkdir -p "$W/$RUN"
$P deployment/export_bm_tracker_onnx.py --checkpoint "results/$RUN/last.ckpt" \
    --output "$W/$RUN/onnx"
```

For each export compare the raw command with a bounded command on identical full clips.
The guard first applies the model's joint ranges. During shoulder motion it uses the
highest coupled roll limit between measured and commanded pitch, plus the selected
margin. The previous action and the simulated bus both receive the bounded command.
A margin of zero still enables the guard. Omitting the option preserves the raw replay.
This guard runs in the replay program and is external to the ONNX policy.

```bash
for policy in baseline "$RUN"; do
  onnx="$BASE"
  if [ "$policy" = "$RUN" ]; then onnx="$W/$RUN/onnx/unified_pipeline.onnx"; fi
  for mode in raw guard0 guard2; do
    options=()
    if [ "$mode" != raw ]; then options=(--command-margin-deg "${mode#guard}"); fi
    out="$W/$policy-$mode"
    "$P" "$M/sim/motion/replay_mujoco.py" "$onnx" "$W/mini_motions.pt" "$out.pt" \
        --covers --record-drives --max-rms-rated 1 "${options[@]}" || echo "Review $out"
    "$P" "$M/sim/motion/diagnose_tracking.py" "$out.pt" "$W/mini_motions.pt" "$out"
  done
done
```

The torque check flags a clip if any joint's RMS torque exceeds its rated torque.
It writes the replay before returning a failure. Inspect `rms_over_rated` per clip
and joint, and compare `drive_trace.requested_rad` against `issued_rad` in guarded
rollouts. A bounded command can still miss the target or cause a collision under
load and delay. Check the actual replay geometry separately.

**Trial results.** The training library kept all 30 full motions and added three
squat windows and one pick-up window. A time limit interrupted the first run after
its epoch-30 checkpoint. The experiment restored that checkpoint's training state
and skipped the extra evaluation normally triggered by a restart in the local
ProtoMotions copy. The command above runs all 40 updates continuously.

The full-clip comparisons use 14,070 samples per policy with covers, simulated
torso position, 11.1 V, 10 ms command delay, seed 0 and the 2° guard. The table shows
each clip's lowest measured pelvis height. RMS is the highest joint RMS torque as a
percentage of rated torque across the library.

| Run | Squat | Pick-up | Highest RMS | Sustained error intervals |
|---|---:|---:|---:|---:|
| Rebuilt reference | 137.7 mm | 140.4 mm | — | — |
| v8b on rebuilt reference | 236.1 mm | 240.6 mm | 63% | 721 |
| 10 updates | 236.8 mm | 241.1 mm | 61% | 678 |
| 40 updates | 235.1 mm | 239.7 mm | 62% | 570 |

The reference holds near its minimum for 0.58 s in the squat and 0.82 s in the
pick-up. None of these replays reached either hold. At the target minima the
40-update replay measured 237.7 mm and 240.1 mm respectively. The default frame
review still flagged 29 of the 30 clips.

The raw 40-update export drove the left shoulder yaw against its stop in drink,
pour and carry-walk, reaching 195%, 263% and 149% of rated torque by RMS. The guard
changed at least one command in 4,306 of the 14,040 control intervals. This limits
the simulated load but leaves hand-clearance errors. Keep this checkpoint experimental.
See the [Reframe motion tests](../../docs/reframe.md#motion-tests) for the CAD results.

### Inspecting tracking frame by frame

Run the frame review on a saved training evaluation and again on the exported policy before
publishing a skill. Use the exact packaged robot reference used for each run. From the
ProtoMotions checkout, with the matching Mini MJCF installed:

```bash
$P "$M/sim/motion/diagnose_tracking.py" "$NEWTON_ROLLOUT" "$REFERENCE" "$W/review-training" \
    --alignment newton
$P "$M/sim/motion/replay_mujoco.py" "$ONNX" "$REFERENCE" "$W/drive-replay.pt" \
    --covers --odometry feet --record-drives
$P "$M/sim/motion/diagnose_tracking.py" "$W/drive-replay.pt" "$REFERENCE" "$W/review-export"
```

Open the output directory's `index.html` in a browser. Each skill shows the fitted robot
target beside the simulated replay at the same scale and floor height. Drag either robot to
rotate both, or use **View** for a preset angle or the front and side joint overlays. Each
model follows its own pelvis horizontally so long walks stay in view. Use the travel error
timeline to check drift.

The HTML embeds the link poses and simplified visual meshes from the covered Mini URDF.
The viewer works offline with JavaScript enabled and requires no GPU. If a checkout lacks
the STL files, the viewer labels and draws approximate part envelopes. To include the
detailed model, run `python -m cad.build` from the repository root with the CAD extra,
then regenerate the report. Mesh simplification affects only the display.

A sustained error names the joint or body and links to the first, worst and last frame.
`summary.json` includes the corresponding
times and fractional source frames for locating the same phase in training data. Pelvis height
is measured from the ground, horizontal travel from each trajectory's starting point, and limb
placement relative to each pelvis and heading. This distinguishes a shallow squat from a hand
that misses despite the pelvis following the target.

The depth link opens the frame with the lowest target pelvis height. The index compares
the two heights at that frame. Each clip's `pelvis_depth` in `summary.json` also records
the replay's own minimum and the longest continuous holds within 1 cm of the target
minimum, separately and simultaneously. Timing is measured between sampled endpoints
over the scored portion, so check coverage before interpreting the result.

The default review flags errors lasting at least 0.12 s at more than 4 cm in pelvis height,
8 cm in horizontal travel, 20° in heading, 15° in pelvis tilt, 6 cm in any body position or
25° in any hinge angle. These are adjustable review thresholds. Choose the acceptance limits
for a new skill based on its task. For example, to require squat height to stay within 4 cm
except for transients shorter than 0.12 s:

```bash
$P "$M/sim/motion/diagnose_tracking.py" "$W/drive-replay.pt" "$REFERENCE" "$W/review-squat" \
    --clip squat --height-cm 4 --min-duration-s 0.12 --gate-channel height --fail-on-findings
```

The command writes the full report and returns status 1 when a selected measurement fails or
the selected clip has missing, extra or incomplete coverage. Omit `--clip` and
`--gate-channel` to check every reference clip and measurement, including newly added skills.
Recheck the whole library after changing a checkpoint or controller. Keep the reference
feasibility, CAD clearance and torque checks alongside the tracking review.

**Reading a discrepancy.** In the unassisted squat at 7.76 s the reference right knee bends to
135°. The v8b export issues 70.1°, the delayed target averages 70.0°, and the simulated joint
reaches 72.3°. Its PWM stays below the cap throughout that control interval. At the same time
the reference pelvis is 13.3 cm high and both the epoch-1200 training snapshot and exported
policy are about 24.0 cm high. This localizes most of the depth error to the learned
command. A particular reward term, action scale or training distribution needs its own
controlled experiment. When the issued command follows the target but the joint misses,
inspect the applied command after delay, the joint range, torque and PWM at that interval.
Servo position commands can lead the reference to produce force. Compare consecutive frames
and test an intervention before assigning a cause. In the assisted gallery run at that
same frame, the right knee command is 130.6°, the measured angle is 133.3° and pelvis
height is 13.5 cm.

New replay files label their timing convention. Older MuJoCo replays take `--alignment player`
(the player's endpoint-inclusive sampling). Newton evaluation files take `--alignment newton`
(first pose after one control step). Use `--alignment time` for uniformly sampled captures
beginning at time zero. Drive telemetry describes the interval **ending** at each pose. The
reset frame has no incoming command. Pose-only captures still support all six tracking checks.
For a model stored elsewhere, pass `--mjcf PATH`; the body and joint order must match the
recording. New drive recordings also verify the reference file's SHA-256.

### Fitting deep poses around the belly cover

On Reframe the original squat and pick-up targets clear the installed torso and thighs.
Check any new targets with the CAD and simulation extras installed. From the Mini
repository root, with `W` set to the work folder, run

```bash
python -m cad.check_thigh_clearance --installed --min-gap-mm 2 "$W"/retargeted/*_retargeted.npz
```

The optional fitting experiment below addressed overlap on the original Mini. A clip
can clear the hardware yet miss the intended depth in replay. Check the issued commands
and actual pelvis height before changing a target that already clears.

Start with copies of the fitted, balanced squat and pick-up NPZs in a separate directory. From
the ProtoMotions checkout with the covered model installed, run the additional clearance fit.
It adjusts pelvis and leg poses, keeps the feet near their targets, and limits the final joint
speeds. The 12 mm target between the simple boxes allows room for details of the printed parts.
The CAD check measures the actual remaining overlap in each pose.

```bash
$P $M/sim/motion/fix_balance.py . "$CROUCH/retargeted" --thigh-clearance
(cd "$M" && .venv/bin/python -m cad.check_thigh_clearance "$CROUCH"/retargeted/*_retargeted.npz)
```

Use absolute paths for `M` and `CROUCH`. Convert the revised NPZs with their original contact
labels, run the sole-height correction, and package them as in the steps above. Then run
`check_feasibility.py <revised-library.pt> --reject-collisions`. Its exit code checks for
self-collision. Read the speed, torque, balance and sliding-foot columns separately.

On the original Mini, all 570 revised frames cleared the printed thigh and torso parts. At empty
pack voltage both reference clips stayed within available torque and joint speed at every
sample. The squat still had three unbalanced frames. A foot labeled planted traveled up to
6.1 cm in the squat and 2.9 cm in the pick-up. In nominal v8b replay with foot odometry, the
pelvis reached 24.0 cm against a 13.7 cm squat target and 23.0 cm against a 17.1 cm pick-up
target. The Reframe stance adjustment above addresses the contact gap. Accurate depth
under servo load still needs a separate replay check.

### IMU and contact reports

Run the assisted command with `--odometry imu` to replace simulated base pose
feedback with virtual board readings and encoders. Each clip starts with a known
orientation. The [filter](inertial.py) integrates the pelvis gyro at 500 Hz and
uses accelerometer tilt correction at 0.2 per second when specific force is within
0.5 m/s² of gravity. The sensors use the board offset in the mass layout. At noise
scale 1, the stress model adds independent uniform errors up to 0.02 rad/s and
0.2 m/s² plus a per-clip gyro bias up to 0.004 rad/s per axis. The default scale
is 0.5. These are assumed errors. Heading has no absolute correction. Stance
odometry uses the estimated orientation. The simulator's pose scores the result.

`--physics-poses` also writes `quality.json` in that directory. It lists the
requested and applied bus delay, estimator errors, depth, torque and maximum
measured excursion outside a joint stop. The [contact log](contact_log.py)
reports foot loads and cumulative load-weighted tangential travel in left,
right order. A foot counts as planted above 1 N. Travel accumulates in either
direction and differs from net displacement. The log records the longest
unsupported interval, fraction with both feet loaded, and peak summed normal
load by other body pair. Review the latter against the task, for example
the intentional palm contact in a clap.

See the [sensor results](../../docs/skills.md#foot-clearance-and-sensor-estimates),
[separate tabletop grasp](../../docs/skills.md#tabletop-pick-up) and
[experimental learned planner](../../docs/assist-training.md). The latter can
replace the inverse dynamics estimate with `--learned-plan FILE`. Replay records
the checkpoint hash. The analytical planner remains the default.

### Replaying with stance-foot odometry

The v8b tracker expects a torso position in world coordinates. On level ground the joint encoders
and pelvis orientation can estimate that position. Forward kinematics gives the position of each
sole corner relative to the pelvis. A corner staying near the floor across consecutive samples
gets more weight when estimating how far the pelvis moved. Height comes from the lowest corner.
The estimator starts a local coordinate frame for each clip. The default replay uses simulator
position for comparison. Both modes score the recorded pose at the same timestamp as the reference.

```bash
$P $M/sim/motion/replay_mujoco.py $W/onnx/unified_pipeline.onnx $W/mini_motions.pt $W/feet.pt --covers --odometry feet
$P $M/sim/motion/check_tracking.py $W/feet.pt $W/mini_motions.pt
```

All 30 clips passed with the 4.23 kg covered model at 11.1 V, 10 ms delay, seed 0, and at
10.5 V, 20 ms delay, seed 1. At nominal voltage the mean of the per-clip mean hand and foot errors
was 3.2 cm and 2.2 cm respectively with either source of torso position. The median of the
per-clip peak horizontal odometry errors was 1.1 cm and the worst was 10.9 cm (right sidestep).
The worst at 10.5 V was 11.6 cm. These are 8–9.5 s clips with half the walking check's encoder
noise and simulator orientation standing in for a fused IMU reading. A sliding sole, loss of foot
contact or accumulated heading error can move the estimate. Long runs and measured IMU and
encoder timing are the next checks.

## Results

These historical results describe the original learned tracker. For the current
assisted replay see the [skills page](../../docs/skills.md). The original tracker
was trained on the 30 clips retargeted again after the description's changes, on the
model with the shells (3.90 kg; `setup_protomotions.py --covers`): 3,000 epochs from scratch with
the servo-load penalty at a weight of 0.5, then 1,000 more warm-started from it (`--checkpoint`,
`--training-max-iterations 1000`; a warm start counts its epochs from zero, so that is the number
still to run), 16,384 robots on one GPU, about 7 hours in all with other training sharing the
GPU. It was then warm-started twice more with the tracking tolerances scaled to the mini (the fall
threshold, the anchor and body-position terms and their reward widths roughly halved, sized for
a 1.5 m robot until then) and a 0-20 ms delay on the commands (ProtoMotions'
`LatencyDomainRandomizationConfig`): about 620 epochs on the clips as they were (a 1,500-epoch run
stopped early), then 1,000 on the clips with the squat and pick-up rebalanced (`fix_balance.py`),
about 5 hours more; and once more, 1,500 epochs, with the stance feet kept level in the squat's
and pick-up's references, those two clips drawn four times as often and the two-hand wave three
times (`weight_motions.py`), and the servo gains spread per robot, about 5.5 hours. Last, 3,000
epochs on the clips fitted to the robot (`check_feasibility.py`, `fit_servos.py`), with the policy's
inputs clamped at 20 rather than 5 and a clip counted as failed in evaluation, and so drawn more
often, when any body strays over 20 cm from its reference, not only the pelvis, about 10 hours.
Every clip stays upright in Newton, and in the MuJoCo check on the servo model, on the
model with the shells, the carry handle and the e-stop (4.06 kg), all 30 do:

| | 25 clips, weight 0.1 then 0.5 | 30 clips, 3.59 kg | 30 clips, 3.90 kg with the shells | the same, scaled tolerances and delay, balanced clips | level feet, weighted clips, servo spread (checked at 4.06 kg) | clips fitted to the robot, body-error evaluation |
|---|---|---|---|---|---|---|
| Hardest-working joint, worst clip (RMS / rated) | 79% | 86% (arms raise) | 83% (arms raise) | 71% (screw bulb) | 61% (jog) | 58% (jog) |
| Joint error, walk | 8.7° | 16.2° | 7.3° | 6.8° | 7.4° | 9.3° |
| Hands, feet, walk | 3.6, 3.7 cm | 4.0, 3.5 cm | 3.0, 3.6 cm | 2.9, 3.1 cm | 3.0, 3.0 cm | 3.3, 2.4 cm |
| Hands, wrist clips | | 3.0-8.6 cm | 2.3-7.7 cm | 1.6-5.2 cm | 1.1-4.0 cm | 2.5-3.7 cm |
| Hands, arms raise and clap | | | 12 cm | 4.4, 5.1 cm | 4.5, 4.0 cm | 2.6, 2.7 cm |
| Distance, sidesteps and walking back | | | 54-63% | 90-95% | 92-103% | 89-102% |
| Pelvis lowest, squat (reference 0.15 m) | | | 0.27 m | 0.26 m | 0.23 m | 0.24 m |

The earlier, 25-clip tracker's development showed what the load penalty does: without it the
tracker held both hip rolls at 4.4 N·m standing still (280% of rated), and with it the legs stopped
pressing against each other and the joints followed their targets more closely. What is still off:

- **The two-hand wave** now holds in MuJoCo, the hands 8.8 cm from the reference's on average
  (41 cm, and a fall, before), but the policy raises the shoulders to about 90° where the
  reference goes to about 145°, putting the hands nearly where they belong with the rest of the
  arm. The other clips track 1-3° worse in joint angle than before the clips were fitted, the hands
  and feet about the same.
- **Squat and pick-up** stop with the pelvis at 0.24 and 0.25 m against the reference's 0.15 m (0.23
  and 0.24 m before the clips were fitted). The
  retargeted references had the centre of mass 5.3-5.6 cm ahead of the soles' middle at the
  bottom, at the toes, which no policy can hold; `fix_balance.py` brings it within 2.9 cm, but the
  tracker trained on the balanced clips went only 1 cm deeper, and levelling the feet and
  drawing the clips four times as often 3 cm more. The servos are not the limit (the
  hardest-working joint runs at 40-43% of rated in these clips, and the torque check takes the
  robot down to a deep squat, knee 120°, within the torque rule). `replay_mujoco.py` counts a pelvis 0.10 m *below* the reference as a
  fall; it used to count 0.10 m either way and so flagged these two, though the robot stayed up.
  Raising the hip pitch's and knee's action scale to 1.0 took the squat to 0.18 m and the pick-up
  to 0.22 m, with the hardest-working joint at up to 75% of rated. A load penalty twice as strong
  on top cooled it to 48% but put the squat back at 0.25 m and dropped the jog (decisions
  2026-12-06).

## Left-hand wave, hand-over and knob turn

Three additional references reflect the fitted right-hand clips across the robot's initial
sagittal plane. The generator swaps foot contacts and uses the URDF joint axes to determine
which angles reverse sign. The existing v8b tracker can play them without retraining.
`--mirror-policy` reflects the measured state and reference before inference, then maps the
command back to the physical joints. The servo dynamics, voltage, command delay and contact
simulation act on the actual left side of the covered model. A physical machine with unequal
left and right servo response or load may track differently.

The motion data and trained weights live in the external work folder. From the ProtoMotions
checkout, set `L` to a fresh output directory and `ONNX` to the v8b export. Use the fitted,
balance-corrected right-hand sources in `$W` from the steps above.

```bash
L="$W/left_skills"
ONNX="$W/onnx_v8b/unified_pipeline.onnx"
$P "$M/sim/motion/mirror_skills.py" "$W" "$L" wave hand_over turn_knob
$P data/scripts/convert_pyroki_retargeted_robot_motions_to_proto.py \
    --retargeted-motion-dir "$L/retargeted" --output-dir "$L/proto" --robot-type marvin_bot_mini \
    --contact-labels-dir "$L/contacts" --apply-motion-filter --force-remake
$P "$M/sim/motion/fix_sole_height.py" . "$L/proto"
$P protomotions/components/motion_lib.py --motion-path "$L/proto" --output-file "$L/left_skills.pt" --device cpu
$P "$M/sim/motion/replay_mujoco.py" "$ONNX" "$L/left_skills.pt" "$L/replay.pt" \
    --covers --voltage 11.1 --delay-ms 10 --seed 0 --mirror-policy --reference-grip
$P "$M/sim/motion/check_tracking.py" "$L/replay.pt" "$L/left_skills.pt" --active-hand left --max-grip-rms 5
```

In three paired runs, the unmodified tracker fell during hand-over and knob turn and missed
the wave reference by 24 cm at the jaw. With the reflected policy all nine replays stayed upright
and within the 20 cm body-error limit. Grip accuracy was a separate problem.
`--reference-grip` sends the clip's two gripper angles to the simulated position servos
and feeds the issued targets back to the tracker. The table shows errors at nominal pack voltage.

| Left-hand clip | Mean active hand error | Wrist yaw RMS | Learned gripper RMS | Scheduled gripper RMS |
|---|---:|---:|---:|---:|
| Wave | 3.0 cm | 15.7° | 7.7° | 0.0° |
| Hand-over | 4.0 cm | 7.5° | 24.5° | 1.3° |
| Turn knob | 3.9 cm | 8.8° | 34.8° | 2.0° |

Hand and wrist columns use the scheduled-grip run. Across 10.5 V / 20 ms (seed 1),
11.1 V / 10 ms (seed 0) and 12.6 V / 5 ms (seed 2), each clip passed both gates with
scheduled grip and the default sensor noise. The largest gripper RMS error was 2.4°.
Replacing ground-truth position with `--odometry feet` also passed all three at 10.5 V /
20 ms. These clips model the hand motion in free space. Held-object contact, release under
load, torque against a real knob and hardware tracking remain unmeasured.

## Getting up (not working)

`generate_kimodo.py getup` makes two get-up clips, from the back and face down, and the pipeline
takes them as it does the others (`retarget_mini.py` scales their trunk along the body's axes,
`fix_sole_height.py` puts the lowest body on the floor in every frame, `fix_balance.py` skips
them); `slow_getup.py` plays their rise slower, after `add_hand_motion.py`. Trackers trained with
them did not get up, at full or half speed: the retargeted clips hold the robot up on its palms
with its knees in the air, and stand it with the centre of mass behind its feet (decisions
2026-11-30). They are not in the tracker's set.

## Data licences

As for Marvin Bot: motion data is not committed. Kimodo's models are under the NVIDIA Open Model
License (NVIDIA claims no rights in the motions they generate) and were trained on Bones Studio's
motion capture; its text encoder is Meta's Llama 3 8B Instruct under the Meta Llama 3 Community
License and the LLM2Vec adapters (MIT). Each user accepts those licences when downloading the
models; nothing from them is redistributed here. ProtoMotions' own sample motions (the BONES-SEED
dataset) are not used. ProtoMotions' and PyRoki's code is Apache-2.0 and MIT.
