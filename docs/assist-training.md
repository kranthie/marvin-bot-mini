# Experimental deep stance training

The default [motion replay](../sim/motion/README.md) uses analytical inverse dynamics
for deep, two-footed stances. The optional `--learned-plan` experiment predicts the
extra servo angle needed after compensating for bus delay and motor damping.
The v8b ONNX policy continues to drive the other 28 motions. There is no shipped
student checkpoint or change to a hardware controller.

## What the student learns

A covered, assisted teacher run at 11.1 V, 10 ms delay and seed 0 supplied 14,040
control intervals. The trainer checked that the 13,094 ordinary requests matched
v8b before the clearance corrections. It fitted only the 946 squat and pick-up
intervals. Row zero of each recorded clip has no incoming command. A request
recorded at row *k + 1* belongs to the observation at *k*.

The planner keeps the stance selection, flat-foot inverse kinematics, 45 ms
smoothing and live ankle pitch feedback. A CPU network with two 128-unit SiLU
hidden layers predicts 27 angle corrections from the fitted joint angles, speeds
and accelerations. Central differences reach two frames ahead (40 ms at 50 Hz).
The stance fit and smoothing use a prerecorded clip. This is an offline planner.

The training labels are the teacher's requested angles before command guards,
minus the delayed, damped position estimate. They include any feedback the
teacher applied in that rollout. Live feedback remains enabled in the student,
so some correction can be counted twice. Replay still applies joint bounds,
clearance checks and the original servo model.

## Results in simulation

The direct attempt to learn a correction to v8b on all 30 clips reached a mean
deep-joint request error of 0.108° on its training trace. In closed loop, pick-up
missed the depth and hold requirements and fell on the separately retargeted
library. A second attempt used an 80 ms joint lookahead with stance selection
and ankle feedback. It tracked the published deep motions but exceeded the
50 ms torque burst limit on the alternate squat (118 ms). The final experiment
uses the fitted leg poses described above.

All 30 published clips passed the replay's fall, body-distance and torque checks
at each of three operating points. Only the two deep motions used the student.
The other motions still have sustained frame-level deviations. In the nominal
comparison their issued commands matched the regular controller exactly.

| Library and settings | Squat peak height error | Squat hold | Pick-up peak height error | Pick-up hold |
|---|---:|---:|---:|---:|
| Published, 11.1 V, 10 ms, seed 0 | 4.74 mm | 0.48 s | 6.32 mm | 0.62 s |
| Published, 10.5 V, 20 ms, seed 1 | 5.37 mm | 0.52 s | 6.76 mm | 0.64 s |
| Published, 12.6 V, 5 ms, seed 2 | 4.14 mm | 0.48 s | 5.88 mm | 0.60 s |
| Alternate, 11.1 V, 10 ms, seed 6 | 4.28 mm | 0.58 s | 3.51 mm | 0.78 s |
| Alternate, 10.5 V, 20 ms, seed 4 | 5.35 mm | 0.58 s | 3.70 mm | 0.78 s |
| Alternate, 12.6 V, 5 ms, seed 5 | 4.40 mm | 0.58 s | 3.29 mm | 0.76 s |

Delay rounds to the nearest 2 ms physics step, so the 5 ms request used 4 ms.
Hold means simultaneous time within 10 mm of the reference low point. The
published reference holds are 0.52 s and 0.64 s, the alternate holds 0.58 s and
0.82 s. Each of these twelve deep motion checks had zero sustained findings
with all six frame diagnostics enabled. The alternate library contains new
retargets of the same motions. It tests transfer across references. Generalization to new skills remains untested.

At a further withheld 11.8 V, 14 ms and seed 23, all four deep replays had zero
sustained findings. The published pick-up hold was 0.62 s with the student and
0.64 s with the analytical planner. On the alternate squat, peak height error
was 4.25 mm with the student and 2.41 mm with the analytical planner. The
experiment gives no reason to change the default. No physical grip, hardware
durability or real sensor performance was tested.

## Reproduce

Use the [ProtoMotions setup](../sim/motion/README.md) and matching external v8b
ONNX export, YAML metadata and motion library. From the repository root set
`PROTO`, `ONNX` and `MOTIONS` to the absolute paths of the checkout, ONNX file
and published 30-clip library. Activate its Python environment first.

```bash
ROOT=$PWD
OUT="$ROOT/outputs/assist-experiment"
mkdir -p "$OUT"
export PYTHONPATH="$ROOT:$ROOT/sim/motion:$ROOT/sim/mujoco:${PYTHONPATH:-}"
cd "$PROTO"

python -m sim.motion.replay_mujoco "$ONNX" "$MOTIONS" "$OUT/teacher.pt" \
  --covers --assist --record-drives --voltage 11.1 --delay-ms 10 --seed 0
python -m sim.motion.train_assist "$OUT/teacher.pt" "$MOTIONS" \
  --out "$OUT/servo-plan.pt"

python -m sim.motion.replay_mujoco "$ONNX" "$MOTIONS" "$OUT/test.pt" \
  --covers --assist --record-drives --learned-plan "$OUT/servo-plan.pt" \
  --voltage 11.8 --delay-ms 14 --seed 23 --clips 11 28
python -m sim.motion.diagnose_tracking "$OUT/test.pt" "$MOTIONS" "$OUT/review" \
  --clip squat --clip pick_up --fail-on-findings
```

The trainer uses 2,500 AdamW steps, batches of 256 and seed 123. Its output path
must be new. To measure open-loop error against another analytical teacher run,
pass that trace and its matching library with `--evaluate "$OUT/servo-plan.pt"`.
For the published rows in the table, omit `--clips` so earlier motions consume
the same sequence of sensor noise. For the alternate rows use the alternate
library and select its two deep indices. A replay's source library hash, joint
order and control period must match the inputs used to score it.
