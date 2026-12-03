"""Do rough-ground policies climb stairs in Isaac Lab itself, not just in the MuJoCo check?

Each robot starts on the 1 m floor of an inverted stair pyramid (every way out climbs), facing a
random way, commanded straight ahead at a fixed speed with no pushes. Prints for one step height
the share of robots whose pelvis rose two steps or more, the median rise and distance, and how
many fell. Cross-checks sim/mujoco/check_policy.py --stairs, which builds its own stairs and
height map: when the two disagree, the MuJoCo side is suspect; when they agree, the policy is.

Usage (from an Isaac Lab 3.0 checkout, with this package installed; see README.md):
  uv run --no-sync python <repo>/sim/isaaclab/check_stairs.py --checkpoint <model.pt> --height 0.03
  MARVIN_BOT_MINI_BARE=1 ...   # for a policy trained on the bare frame
"""

import argparse
import sys
from pathlib import Path

from isaaclab.app import add_launcher_args, launch_simulation
from isaaclab_tasks.utils import resolve_task_config, setup_preset_cli

parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
parser.add_argument("--task", default="MarvinBotMini-Velocity-Rough")
parser.add_argument("--checkpoint", type=Path, required=True)
parser.add_argument("--height", type=float, default=0.03, help="step height, m")
parser.add_argument("--envs", type=int, default=64)
parser.add_argument("--seconds", type=float, default=15.0)
parser.add_argument("--speed", type=float, default=0.25, help="forward command, m/s")
add_launcher_args(parser)
args, overrides = setup_preset_cli(parser)

import gymnasium as gym  # noqa: E402
import isaaclab.terrains as terrain_gen  # noqa: E402
import torch  # noqa: E402
from isaaclab.terrains import TerrainGeneratorCfg  # noqa: E402
from isaaclab_rl.rsl_rl import (  # noqa: E402
    RslRlVecEnvWrapper,
    check_rsl_rl_version,
    create_rsl_rl_runner,
    handle_deprecated_rsl_rl_cfg,
)

sys.path.insert(0, str(Path(__file__).resolve().parent))
import marvin_bot_mini.tasks  # noqa: E402, F401  (registers the tasks)


def main() -> None:
    env_cfg, agent_cfg = resolve_task_config(
        args.task, "rsl_rl_cfg_entry_point", play_mode=True, overrides=overrides
    )
    h = args.height
    env_cfg.scene.num_envs = args.envs
    # one row of tiles at one height, 12 cm treads as in training
    env_cfg.scene.terrain.terrain_generator = TerrainGeneratorCfg(
        size=(4.0, 4.0),
        border_width=2.0,
        num_rows=1,
        num_cols=8,
        horizontal_scale=0.05,
        vertical_scale=0.005,
        slope_threshold=0.75,
        use_cache=False,
        curriculum=False,
        sub_terrains={
            "inv": terrain_gen.MeshInvertedPyramidStairsTerrainCfg(
                proportion=1.0,
                step_height_range=(h, h),
                step_width=0.12,
                platform_width=1.0,
                border_width=0.5,
                holes=False,
            )
        },
    )
    env_cfg.scene.terrain.max_init_terrain_level = 0
    env_cfg.curriculum.terrain_levels = None
    env_cfg.curriculum.forward_speed = None
    cmd = env_cfg.commands.base_velocity
    cmd.ranges.lin_vel_x = (args.speed, args.speed)
    cmd.ranges.lin_vel_y = (0.0, 0.0)
    cmd.ranges.ang_vel_z = (0.0, 0.0)
    cmd.rel_standing_envs = 0.0
    cmd.resampling_time_range = (1000.0, 1000.0)
    env_cfg.events.push_robot = None
    env_cfg.episode_length_s = args.seconds + 5
    with launch_simulation(env_cfg, args):
        agent_cfg = handle_deprecated_rsl_rl_cfg(agent_cfg, check_rsl_rl_version())
        env = RslRlVecEnvWrapper(gym.make(args.task, cfg=env_cfg))
        runner = create_rsl_rl_runner(env, agent_cfg)
        runner.load(str(args.checkpoint))
        policy = runner.get_inference_policy(device=env.unwrapped.device)
        base = env.unwrapped
        robot = base.scene["robot"]
        obs = env.get_observations()
        z0 = robot.data.root_pos_w.torch[:, 2].clone()
        xy0 = robot.data.root_pos_w.torch[:, :2].clone()
        rise = torch.zeros_like(z0)
        dist = torch.zeros_like(z0)
        fell = torch.zeros_like(z0, dtype=torch.bool)
        with torch.inference_mode():
            for _ in range(round(args.seconds / base.step_dt)):
                obs, _, dones, _ = env.step(policy(obs))
                fell |= dones.bool()  # a reset robot no longer counts
                z = robot.data.root_pos_w.torch[:, 2]
                d = (robot.data.root_pos_w.torch[:, :2] - xy0).norm(dim=1)
                rise = torch.where(fell, rise, torch.maximum(rise, z - z0))
                dist = torch.where(fell, dist, torch.maximum(dist, d))
        steps = rise / h
        print(
            f"{args.checkpoint.parent.name} {h * 100:.1f} cm: "
            f"{(steps >= 2).float().mean():.0%} rose 2+ steps, median rise {steps.median():.1f} "
            f"steps ({rise.median() * 100:.1f} cm), median distance {dist.median():.2f} m, "
            f"{fell.float().mean():.0%} fell"
        )
        env.close()


if __name__ == "__main__":
    main()
