"""Go2 object navigation: one entry point for the no-robot demo and the real robot.

python app.py                       sensor and model viewer with synthetic inputs (no robot)
python app.py --mode five-move      full search-and-approach episode with a mock robot
python app.py supervised ...        the same episode on a real Go2 (see docs/RUN_A_SESSION.md)
python app.py review --session DIR  HTML report of a finished episode
"""

import argparse
import getpass
import os
from pathlib import Path
import sys
import tempfile

# Import this checkout's package even if another copy is installed in the environment.
ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "src"))

from go2_perception.vln import session_runner
from go2_perception.vln.web_modes import WebsiteMode


# Synthetic sessions write a few megabytes; do not demand the 20 GiB of free disk that
# recording a live robot session requires.
SMALL_DEMO_STORAGE = ["--min-free-disk-gb", "1"]


def observe(args, output, website):
    """Show camera, LiDAR and model proposals for a typed target. Nothing can move the robot."""
    from go2_perception.sensors import default_source_args

    options = default_source_args(args, args.workspace)
    if args.model == "lightnav":
        options += [
            "--backend",
            "lightnav",
            "--model-python",
            str(args.workspace / "envs/model/bin/python"),
            "--assets",
            str(args.workspace / "weights/lightnav"),
            "--device",
            args.device,
        ]
    else:
        options += ["--mock-pointing", "alternate"]
    if args.source == "synthetic":
        options += SMALL_DEMO_STORAGE
    return session_runner.main([*options, "--output", str(output)], website=website)


def five_move(output, website):
    """Run the same episode policy and executor with a synthetic camera, LiDAR and robot."""
    from go2_perception.vln.motion_profile import PROFILE
    from go2_perception.vln.supervised_launch import main as supervised

    return supervised(
        [
            "--navigation-mode",
            "mock",
            "--five-move-episode",
            "--profile",
            PROFILE,
            "--lidar",
            "synthetic",
            "--move-budget",
            "10",
            *SMALL_DEMO_STORAGE,
            "--output",
            str(output),
        ],
        website=website,
    )


def supervised_operator(argv):
    """Run one bounded search-and-approach episode on the real Go2 (separate process)."""
    parser = argparse.ArgumentParser(prog="app.py supervised", description=supervised_operator.__doc__)
    flags = parser.add_mutually_exclusive_group(required=True)
    flags.add_argument("--prepare-only", action="store_true", help="check calibration and timing evidence, then exit")
    flags.add_argument(
        "--live-exclusive",
        action="store_true",
        help="run on the robot; needs GO2_SUPERVISED_LIVE=1 and a start click in the browser",
    )
    from go2_perception.vln.supervised_launch import add_episode_limits, valid_episode_limits

    add_episode_limits(parser)
    # The limits used for the filmed search runs.
    parser.set_defaults(move_budget=20, episode_seconds=360, area_radius_m=3, alignment_deg=12)
    parser.add_argument("--autonomous", action="store_true",
                        help="one click starts the episode; the model's own mark is accepted as the target")
    parser.add_argument("--target", default="", help="object to walk to, e.g. dishwasher")
    parser.add_argument("--operator", default=getpass.getuser(), help="operator name recorded with the run")
    options = parser.parse_args(argv)
    if not valid_episode_limits(options):
        parser.error("limits: 1–20 moves, 5–360 seconds, 1.2–3 m area radius, 8–18 degrees alignment")
    action = "--prepare-only" if options.prepare_only else "--live-exclusive"
    launcher = ROOT / "hardware/launch_supervised.sh"
    fields = ("move_budget", "episode_seconds", "area_radius_m", "alignment_deg")
    limits = [item for key in fields for item in ("--" + key.replace("_", "-"), str(getattr(options, key)))]
    print("Episode limits", " ".join(limits), flush=True)
    extra = (["--autonomous"] if options.autonomous else []) + [
        item for key in ("target", "operator") if getattr(options, key) for item in ("--" + key, getattr(options, key))]
    os.execl("/bin/bash", "bash", str(launcher), "five-move", action, *limits, *extra)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv[:1] == ["review"]:
        from scripts.review_target_grounding import main as review_trial
        return review_trial(argv[1:])
    if argv[:1] == ["supervised"]:
        return supervised_operator(argv[1:])
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("--mode", choices=WebsiteMode.names, default="observe", help="page to open first")
    parser.add_argument(
        "--port",
        type=int,
        default=8765,
        help="loopback port (0 picks an available port)",
    )
    parser.add_argument(
        "--workspace",
        type=Path,
        default=Path(os.environ.get("GO2_WORKSPACE", Path.home() / "Robotics/Go2")),
        help="folder for run records, model weights and environments (default $GO2_WORKSPACE or ~/Robotics/Go2)",
    )
    parser.add_argument(
        "--source",
        choices=["synthetic", "replay", "live"],
        default="synthetic",
        help="where camera and LiDAR come from in observe mode",
    )
    parser.add_argument(
        "--episode", type=Path, help="recorded camera episode.json for --source replay"
    )
    parser.add_argument(
        "--lidar-recording",
        type=Path,
        help="recorded LiDAR directory for --source replay",
    )
    parser.add_argument(
        "--model",
        choices=["mock", "lightnav"],
        default="mock",
        help="mock gives canned predictions; lightnav runs the real model in observe mode",
    )
    parser.add_argument("--device", choices=["cpu", "mps", "cuda"], default="mps")
    args = parser.parse_args(argv)
    if args.source == "replay" and (not args.episode or not args.episode.is_file()):
        parser.error("--source replay requires an existing --episode")
    if args.source != "replay" and (args.episode or args.lidar_recording):
        parser.error("recorded inputs require --source replay")
    if args.lidar_recording and not args.lidar_recording.is_dir():
        parser.error("LiDAR recording directory does not exist")
    args.workspace = args.workspace.expanduser().resolve()
    runs = args.workspace / "runs/application"
    if not session_runner.git_ignored(runs):
        parser.error("choose a workspace with a private runs directory")
    runs.mkdir(mode=0o700, parents=True, exist_ok=True)
    root = Path(tempfile.mkdtemp(prefix="site-", dir=runs))
    mode, port, sequence = args.mode, args.port, 0
    try:
        while mode:
            sequence += 1
            output = root / f"{sequence:03}-{mode}"
            website = WebsiteMode(mode, port)
            if mode == "observe":
                code = observe(args, output, website)
            else:
                code = five_move(output, website)
            if code:
                return code
            mode, port = website.next_mode, website.port
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
