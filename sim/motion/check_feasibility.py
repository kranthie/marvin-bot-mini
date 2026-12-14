"""Check, frame by frame, whether the robot can do what a tracker's reference clips ask of it.

The tracker is trained to follow these references; a frame the robot cannot reach, balance or
power is one no policy can track, and the policy learns some other pose there instead. For each
frame of each clip in a ProtoMotions motion library (the converted, balance-fixed clips), on the
training model with the shells:

- range: each joint within robot.yaml's range, and the shoulder roll within its coupled limit;
  "at" a limit within 2° of it (the retarget clamps there, so a clip that sits at a limit asked
  for more);
- collision: the collision boxes of different bodies overlapping (the pairs the training model
  collides; the standing pose has none);
- floor: a body more than 1 cm into the floor, or labelled in contact more than 1 cm above it,
  or a foot labelled down moving more than 1 cm from where it was put down;
- balance: inverse dynamics from the reference's own motion (finite differences) give the wrench
  the floor must supply; it is split over the corners of the bodies labelled in contact, within a
  friction pyramid (mu 0.7), by a bounded least squares that also keeps the joint torques small.
  What the floor cannot supply (pulling, or a centre of pressure outside the soles) is reported
  as the moment left over about the pelvis over the robot's weight: about how far outside the
  soles the centre of pressure would have to be, in cm; a frame with over a tenth of the weight
  left unsupported (nothing labelled in contact where the motion needs the floor) counts too;
- torque and speed: each joint's torque from that split against its servo at the pack's empty
  voltage: over the torque available at the joint's speed (stall less the back-EMF share
  driving the joint, plus it braking) is impossible; over 60% of stall is outside the held-pose
  rule (brief peaks are allowed moving); the clip's RMS against the rated torque.

Usage (in the ProtoMotions environment, after setup_protomotions.py --covers):
  python sim/motion/check_feasibility.py <motions.pt>
  python sim/motion/check_feasibility.py <motions.pt> --clip wave_both   # frame by frame
  python sim/motion/check_feasibility.py <motions.pt> --reject-collisions
"""

import argparse
import math
import re
import sys
from pathlib import Path

import mujoco
import numpy as np
import torch
from scipy.optimize import lsq_linear

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from setup_protomotions import NAME, URDF, joint_specs, mjcf  # noqa: E402

ROBOT = __import__("yaml").safe_load((HERE.parents[1] / "description/robot.yaml").read_text())
PACK = ROBOT["power"]["pack"]
RULE = ROBOT["torque_rule"]["peak_share_of_stall"]
AT = 2.0  # deg: at a limit
SINK, LIFT = 0.01, 0.01  # m: into the floor; a contact label above it
MU = 0.7
UNBALANCED = 0.01  # m: the centre of pressure that far outside the contacts
UNHELD = 0.1  # of the weight: force the floor cannot supply (no contact where one is needed)
SLIDE = 0.01  # m: a foot labelled down that far from where it was put down


def ranges() -> dict[str, tuple[float, float]]:
    out = {}
    for j in ROBOT["joints"]:
        for s in ("left", "right") if "{side}" in j["name"] else (None,):
            out[j["name"].replace("{side}", s) if s else j["name"]] = tuple(j["range"])
    return out


def coupled_min(q: dict[str, float]) -> dict[str, float]:
    """Each coupled joint's lowest angle (deg) given the other joint's."""
    out = {}
    for c in ROBOT["coupled_limits"]:
        for s in ("left", "right"):
            pts = np.array(c["min"], dtype=float)
            by = q[c["by"].replace("{side}", s)]
            out[c["joint"].replace("{side}", s)] = float(np.interp(by, pts[:, 0], pts[:, 1]))
    return out


class Model:
    def __init__(self):
        specs = joint_specs()
        xml, self.order = mjcf(specs, URDF.with_name(f"{NAME}_covers.urdf"))
        spec = mujoco.MjSpec.from_string(xml)
        spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[50, 50, 0.05])
        self.m = spec.compile()
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.qadr = np.array([m.jnt_qposadr[m.joint(n).id] for n in self.order])
        self.vadr = np.array([m.jnt_dofadr[m.joint(n).id] for n in self.order])
        v = PACK["v_empty"]
        acts = specs  # their effort and speed are at the nominal voltage
        nom = PACK["v_nominal"]
        self.stall = np.array([acts[n]["effort"] * v / nom for n in self.order])
        self.speed = np.array([acts[n]["speed"] * v / nom for n in self.order])
        self.rated = np.array([acts[n]["rated"] for n in self.order])
        self.floor = m.geom("floor").id
        self.weight = float(m.body_subtreemass[1]) * 9.81
        self.boxes = [g for g in range(m.ngeom) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]
        self.bodies = [m.body(i).name for i in range(1, m.nbody)]
        c = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float)
        self.unit = c
        # friction pyramid edges
        a = MU / math.sqrt(1 + MU**2)
        b = 1 / math.sqrt(1 + MU**2)
        self.edges = np.array([[a, 0, b], [-a, 0, b], [0, a, b], [0, -a, b]])

    def set(self, pos, xyzw, q, v=None, acc=None):
        d = self.d
        d.qpos[:3] = pos
        d.qpos[3:7] = np.asarray(xyzw)[[3, 0, 1, 2]]
        d.qpos[self.qadr] = q
        d.qvel[:] = 0 if v is None else v
        d.qacc[:] = 0 if acc is None else acc

    def corners(self, g):
        d = self.d
        return d.geom_xpos[g] + (self.unit * self.m.geom_size[g]) @ d.geom_xmat[g].reshape(3, 3).T

    def self_contacts(self) -> list[tuple[str, str]]:
        m, d = self.m, self.d
        out = set()
        for k in range(d.ncon):
            c = d.contact[k]
            if self.floor in (c.geom1, c.geom2) or c.dist > -0.002:
                continue
            a, b = (m.body(m.geom_bodyid[g]).name for g in (c.geom1, c.geom2))
            out.add(tuple(sorted((a, b))))
        return sorted(out)


def check_clip(mod: Model, pos, rot, q, contacts, dt, rng, verbose=False):
    m, d = mod.m, mod.d
    n = len(q)
    # velocities and accelerations by central differences, in MuJoCo's generalised coordinates
    qpos = np.zeros((n, m.nq))
    for k in range(n):
        mod.set(pos[k], rot[k], q[k])
        qpos[k] = d.qpos
    qvel = np.zeros((n, m.nv))
    for k in range(n):
        a, b = max(k - 1, 0), min(k + 1, n - 1)
        mujoco.mj_differentiatePos(m, qvel[k], (b - a) * dt, qpos[a], qpos[b])
    qvel = np.nan_to_num(qvel)
    qacc = np.gradient(qvel, dt, axis=0)
    rows = []
    jdof = mod.vadr
    for k in range(n):
        d.qpos[:] = qpos[k]
        d.qvel[:] = qvel[k]
        d.qacc[:] = qacc[k]
        off = int(mujoco.mjtDisableBit.mjDSBL_CONSTRAINT)  # no floor here: it is solved below
        m.opt.disableflags |= off
        mujoco.mj_inverse(m, d)
        m.opt.disableflags &= ~off
        need = d.qfrc_inverse.copy()
        deg = dict(zip(mod.order, np.degrees(q[k]), strict=True))
        # range
        over, at = [], []
        cmin = coupled_min(deg)
        for j, (lo, hi) in rng.items():
            lo = max(lo, cmin.get(j, lo))
            x = deg[j]
            if x < lo - 0.5 or x > hi + 0.5:
                over.append((j, x - (lo if x < lo else hi)))
            elif (x < lo + AT or x > hi - AT) and "gripper" not in j:  # closed is at 0
                at.append(j)
        # floor and contact points
        sink, lifted, pts, owners, planted = 0.0, [], [], [], {}
        for g in mod.boxes:
            body = m.geom_bodyid[g]
            if body == 0:
                continue
            cz = mod.corners(g)
            sink = max(sink, -cz[:, 2].min())
            bi = body - 1
            if contacts[k, bi] > 0.5:
                planted[bi] = d.xpos[body, :2].copy()
                low = cz[cz[:, 2] < SINK]
                if len(low) == 0:
                    lifted.append(mod.bodies[bi])
                for p in low:
                    pts.append(p)
                    owners.append(body)
        # split the floor's wrench over the contact corners, keeping the joint torques small
        nb = len(pts) * 4
        if nb:
            jac = np.zeros((nb, m.nv))
            jp = np.zeros((3, m.nv))
            for i, (p, body) in enumerate(zip(pts, owners, strict=True)):
                mujoco.mj_jac(m, d, jp, None, p, body)
                jac[4 * i : 4 * i + 4] = mod.edges @ jp  # generalised force per unit edge force
            a = jac.T  # nv x nb: qfrc from contact = a @ f
            w = 100.0
            lhs = np.vstack([w * a[:6], a[6:][jdof - 6] / mod.rated[:, None]])
            rhs = np.concatenate([w * need[:6], need[jdof] / mod.rated])
            f = lsq_linear(lhs, rhs, bounds=(0, np.inf), method="bvls").x
            supplied = a @ f
        else:
            supplied = np.zeros(m.nv)
        resid = need[:6] - supplied[:6]
        unbalanced = float(np.linalg.norm(resid[3:])) / mod.weight
        unforce = float(np.linalg.norm(resid[:3]))
        tau = need[jdof] - supplied[jdof]
        mod.set(pos[k], rot[k], q[k])
        mujoco.mj_forward(m, d)
        speed = np.abs(qvel[k][jdof])
        # what the servo has at this speed: less than stall driving the joint, more braking it
        avail = mod.stall * np.clip(1 - np.sign(tau) * qvel[k][jdof] / mod.speed, 0, None)
        rows.append(
            dict(
                over=over,
                at=at,
                coll=mod.self_contacts(),
                sink=sink,
                lifted=lifted,
                unbalanced=unbalanced,
                unforce=unforce,
                planted=planted,
                tau=tau,
                share=np.abs(tau) / mod.stall,
                impossible=np.abs(tau) > avail,
                fast=speed > mod.speed,
            )
        )
        if verbose:
            r = rows[-1]
            hot = np.argsort(-r["share"])[:2]
            top = " ".join(f"{mod.order[h]} {r['share'][h]:4.0%}" for h in hot)
            print(
                f"{k * dt:5.2f}s"
                f" unbal {100 * unbalanced:4.1f}cm {unforce:5.1f}N"
                f" | {top}"
                f" | over {', '.join(f'{j} {e:+.0f}°' for j, e in over) or '-'}"
                f" | at {', '.join(at) or '-'}"
                f" | coll {', '.join('-'.join(p) for p in r['coll']) or '-'}"
                f"{' | sink %.1fcm' % (100 * sink) if sink > SINK else ''}"
                f"{' | lifted ' + ', '.join(lifted) if lifted else ''}"
            )
    return rows


def summarise(name, rows, mod, dt):
    n = len(rows)
    frac = lambda xs: sum(xs) / n  # noqa: E731
    over = {}
    for r in rows:
        for j, e in r["over"]:
            over[j] = max(over.get(j, 0), abs(e))
    at = {}
    for r in rows:
        for j in r["at"]:
            at[j] = at.get(j, 0) + 1
    coll = {}
    for r in rows:
        for p in r["coll"]:
            pair = "-".join(s.replace("_link", "") for s in p)
            coll[pair] = coll.get(pair, 0) + 1
    share = np.array([r["share"] for r in rows])
    tau = np.array([r["tau"] for r in rows])
    imp = np.array([r["impossible"] for r in rows]).any(1)
    rule = (share > RULE).any(1)
    rms = np.sqrt((tau**2).mean(0)) / mod.rated
    unb = np.array([r["unbalanced"] for r in rows])
    unheld = np.array([r["unforce"] for r in rows]) > UNHELD * mod.weight
    # how far a foot labelled down moves from where it was put down
    slide, anchor = 0.0, {}
    for r in rows:
        anchor = {b: anchor.get(b, xy) for b, xy in r["planted"].items()}
        for b, xy in r["planted"].items():
            slide = max(slide, float(np.linalg.norm(xy - anchor[b])))
    hot = int(share.max(0).argmax())
    warm = int(rms.argmax())
    return dict(
        name=name,
        seconds=n * dt,
        unbalanced=frac((unb > UNBALANCED) | unheld),
        slide=slide,
        unb_max=unb.max(),
        impossible=imp.mean(),
        rule=rule.mean(),
        peak=(mod.order[hot], share[:, hot].max()),
        rms=(mod.order[warm], rms[warm]),
        over=over,
        at={j: c / n for j, c in at.items() if c / n > 0.1},
        coll={p: c / n for p, c in coll.items()},
        sink=max(r["sink"] for r in rows),
        lifted=frac([bool(r["lifted"]) for r in rows]),
        fast=np.array([r["fast"] for r in rows]).any(1).mean(),
    )


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("motions", type=Path)
    ap.add_argument("--clip", help="one clip, frame by frame")
    ap.add_argument(
        "--reject-collisions",
        action="store_true",
        help="exit with failure if self-collision boxes overlap by at least 2 mm",
    )
    args = ap.parse_args()
    lib = torch.load(args.motions, weights_only=False, map_location="cpu")
    mod = Model()
    rng = ranges()
    print(
        f"{'clip':15} {'unbal':>6} {'max':>5} {'>avail':>6} {'>60%':>5}"
        f" {'peak torque':>24} {'rms/rated':>24}  limits, collisions"
    )
    checked, collisions = 0, []
    for i, f in enumerate(lib["motion_files"]):
        name = re.sub(r"^(soma|proto)_|_keypoints.*$", "", Path(f).stem)
        if args.clip and name != args.clip:
            continue
        checked += 1
        s, n = int(lib["length_starts"][i]), int(lib["motion_num_frames"][i])
        dt = float(lib["motion_dt"][i])
        sl = slice(s, s + n)
        rows = check_clip(
            mod,
            lib["gts"][sl, 0].numpy(),
            lib["grs"][sl, 0].numpy(),
            lib["dps"][sl].numpy(),
            lib["contacts"][sl].numpy(),
            dt,
            rng,
            verbose=bool(args.clip),
        )
        r = summarise(name, rows, mod, dt)
        notes = []
        if r["over"]:
            notes.append("over " + ", ".join(f"{j} {e:.0f}°" for j, e in r["over"].items()))
        if r["at"]:
            notes.append("at " + ", ".join(f"{j} {c:.0%}" for j, c in r["at"].items()))
        if r["coll"]:
            notes.append("hits " + ", ".join(f"{p} {c:.0%}" for p, c in r["coll"].items()))
            collisions.append(name)
        if r["sink"] > SINK:
            notes.append(f"sinks {100 * r['sink']:.1f}cm")
        if r["lifted"] > 0.05:
            notes.append(f"contact label off the floor {r['lifted']:.0%}")
        if r["fast"] > 0:
            notes.append(f"over no-load speed {r['fast']:.0%}")
        if r["slide"] > SLIDE:
            notes.append(f"a foot labelled down slides {100 * r['slide']:.1f}cm")
        print(
            f"{name:15} {r['unbalanced']:6.0%} {100 * r['unb_max']:5.1f} {r['impossible']:6.0%}"
            f" {r['rule']:5.0%} {r['peak'][0]:>19} {r['peak'][1]:4.0%}"
            f" {r['rms'][0]:>19} {r['rms'][1]:4.0%}  {'; '.join(notes)}",
            flush=True,
        )
    print(
        "unbal: share of frames the floor cannot balance (the centre of pressure over"
        f" {100 * UNBALANCED:.0f} cm outside the contacts, or over {UNHELD:.0%} of the weight"
        " unsupported), max: the largest, cm; >avail: frames a"
        " joint needs more torque than its servo has at that speed (empty pack); >60%: frames over"
        " the held-pose rule;"
        " at: share of frames within 2° of a joint limit"
    )
    if not checked:
        sys.exit(f"No matching clips in {args.motions}")
    if args.reject_collisions and collisions:
        sys.exit(f"Self-collisions in {len(collisions)}/{checked} clips: {', '.join(collisions)}")


if __name__ == "__main__":
    main()
