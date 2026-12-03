"""Convert the generated URDFs to the USDs that MARVIN_BOT_MINI_CFG loads.

Runs Isaac Sim's URDF importer, so it needs the isaacsim extra. Run it again after
tools/build_urdf.py changes the URDFs. Both models are converted, each to its own folder under
sim/isaaclab/usd/ (git-ignored): the robot with its shells, which the tasks train on, and the
bare frame (MARVIN_BOT_MINI_BARE=1 selects it; robot_cfg.MODEL).

Usage (from an Isaac Lab 3.0 checkout, with this package installed; see README.md):
  uv run --no-sync python <repo>/sim/isaaclab/convert_urdf.py
"""

import argparse
import shutil
import sys
from pathlib import Path

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
add_launcher_args(parser)
args = parser.parse_args()

from isaaclab.sim import SimulationCfg  # noqa: E402
from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg  # noqa: E402
from isaaclab_physx.physics import PhysxCfg  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from marvin_bot_mini.robot_cfg import URDFS, USD_DIR, usd_path  # noqa: E402


def main() -> None:
    # the importer needs Isaac Sim (Kit); the PhysX backend launches it
    with launch_simulation(SimulationCfg(physics=PhysxCfg()), args):
        for model, urdf in URDFS.items():
            want = usd_path(model)
            out_dir = want.parent.parent
            shutil.rmtree(out_dir, ignore_errors=True)  # the importer numbers repeat outputs
            cfg = UrdfConverterCfg(
                asset_path=str(urdf),
                usd_dir=str(out_dir),
                fix_base=False,
                merge_fixed_joints=True,
                force_usd_conversion=True,
                # explicit actuator models compute the torques, so the USD drives carry no gains
                joint_drive=UrdfConverterCfg.JointDriveCfg(
                    gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=0.0, damping=0.0)
                ),
            )
            usd = Path(UrdfConverter(cfg).usd_path)
            if usd.name != want.name:  # the importer names its output after the URDF's file
                usd.rename(usd.with_name(want.name))
                usd = usd.parent.rename(want.parent) / want.name
            if usd.resolve() != want.resolve():
                sys.exit(f"importer wrote {usd}, expected {want}")
            print(f"wrote {want.relative_to(USD_DIR.parents[2])}")


if __name__ == "__main__":
    main()
