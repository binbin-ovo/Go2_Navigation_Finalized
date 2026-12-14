# Running an episode on the real Go2

From power-on to a finished episode. This needs the hardware and local setup below; to try the software without a robot, use the commands in the [README](../README.md#try-it-without-a-robot).

## What you need

- A Unitree Go2 on the wired network (the Mac's Ethernet interface is `en9` with the static address `192.168.123.222`; the robot is `192.168.123.161`).
- A workspace folder, `$GO2_WORKSPACE` (default `~/Robotics/Go2`), laid out as:

  | Path | Content |
  |---|---|
  | `code/navigation` | this submission, with no uncommitted changes |
  | `code/control` | separate checkout of the private development repository `binbin-ovo/Go2_Navigation`, branch `feature/go2-high-level-control-audit`, pinned to `6d555d31c6eaa4ee194920925ab96238bf15b128` |
  | `envs/core`, `envs/hw`, `envs/model` | Python 3.12 (application), 3.10 (robot SDK, `.[go2]`), 3.11 (LightNav-0 runtime) environments |
  | `sdk/unitree_sdk2_python` | Unitree's Python SDK |
  | `weights/lightnav` | `checkpoint/`, the team's audited `source-local-v2/` runtime, and both file-hash manifests (`checkpoint_identity.json` and `source_local_v2_identity.json`). The worker validates them before inference. [Checkpoint](https://huggingface.co/LightOriginsHQ/LightNav-0) · [pinned revisions](../configs/pretrained_vln.yaml) |
  | `evidence/hw_readiness` | camera heading and timing measurements (private) |
  | `runs/` | one private folder per episode |

Run every command in the macOS **Terminal app**. A shell without macOS local-network permission receives no camera or LiDAR data. The first run may ask for that permission; allow it.

```bash
export GO2_WORKSPACE=$HOME/Robotics/Go2
cd "$GO2_WORKSPACE/code/navigation"
git status --short   # must print nothing; startup refuses an edited checkout
```

## 1. Optional: measure camera timing for this boot

You can skip this section. The guards need an upper bound on how old a camera image can be. A boot without its own measurement uses a conservative default of 0.25 s, above every bound measured so far (0.128–0.184 s over seven boots); the filmed runs used that default. Measuring gives a tighter bound for the current boot only:

1. Stand the Go2 still. Put the Mac screen 20–40 cm in front of its front camera, filling the view, brightness at maximum.
2. Measure (read-only, about 40 s; the screen flashes black and white):

   ```bash
   PYTHONPATH=src:$GO2_WORKSPACE/sdk/unitree_sdk2_python "$GO2_WORKSPACE/envs/hw/bin/python" hardware/capture_latency.py --iface en9
   ```

   The last line is the evidence path, for example `.../evidence/hw_readiness/capture_latency_20261123_115758.json`.
3. Pin it (edits one file). If it says the boot is already pinned, skip to section 2.

   ```bash
   "$GO2_WORKSPACE/envs/core/bin/python" hardware/update_camera_bound.py <evidence path from step 2>
   ```

4. Check and commit:

   ```bash
   GO2_HARDWARE=0 PYTHONPATH=src:scripts:hardware "$GO2_WORKSPACE/envs/core/bin/python" -m pytest -q tests/test_motion_diagnostics.py tests/test_hardware_guards.py
   ```

   ```bash
   git add hardware/supervised_guards.py && git commit -m "Pin the camera capture bound for this robot boot"
   ```

## 2. Check the setup (no robot motion)

```bash
"$GO2_WORKSPACE/envs/core/bin/python" app.py supervised --prepare-only
```

It must end with a `Trial directory:` line.

## 3. One-click autonomous run

Place the Go2 with nothing within about 0.6 m of it. The target may be out of view. Keep the remote in reach but untouched: any stick or button input stops the episode.

```bash
GO2_SUPERVISED_LIVE=1 "$GO2_WORKSPACE/envs/core/bin/python" app.py supervised --live-exclusive --autonomous --target dishwasher
```

Wait for `Display: http://127.0.0.1:8766/` (the model takes about 45 s to load), open that page and press **Start autonomous navigation**. Nothing else is asked: launching with `--autonomous` is your statement that the area is inspected and you can intervene, and the system accepts the model's own mark as the target. The robot can therefore head for a wrong object if the model marks one. **STOP EPISODE** and the remote stop it at any time.

Default limits, the ones used for the filmed search runs: 20 moves, 360 s, 3 m from the start, a 12° alignment band. Change them with `--move-budget`, `--episode-seconds`, `--area-radius-m` and `--alignment-deg`. The filmed runs that started facing the target used `--move-budget 10 --alignment-deg 15`.

How the robot moves: forward steps of 0.15–0.60 m at 1.0 m/s and turns of 12–30° at 2.0 rad/s, one at a time, each checked against LiDAR before it starts. The Go2's own obstacle avoidance stays on. The approach ends with the head about 0.27–0.34 m from the target. A turn needs the turning body's reach clear on LiDAR, about 0.48 m from the robot's centre (the body reaches 0.45 m; the margin is 0.03 m, so an object right at that edge can be touched if the robot drifts while turning).

## 3b. Supervised run (you confirm the target)

Leave out `--autonomous` and `--target`:

```bash
GO2_SUPERVISED_LIVE=1 "$GO2_WORKSPACE/envs/core/bin/python" app.py supervised --live-exclusive
```

On the page:

1. Type the target (for example `dishwasher`) and your name, tick both boxes after inspecting the area, and press **Authorize episode**.
2. When the page says *identify_or_reject_current_mark*, drag a tight rectangle around the target on image B, then press **This is the requested target** or **This is a different object**.
3. If it later says *reidentify_after_new_view*, do the same on the new image.
4. Only when the Go2 is really at the target, press **Robot has arrived: end the episode**.

## 4. Finish

Type `quit` and Enter in the Terminal, or press Ctrl-C. The record is in `$GO2_WORKSPACE/runs/five_move/trial-*/` (private, never committed). Make an HTML report of it with:

```bash
"$GO2_WORKSPACE/envs/core/bin/python" app.py review --session "$GO2_WORKSPACE/runs/five_move/trial-XXXXXX/session"
```

## Troubleshooting

- **`robot_emergency_stop_engaged`, or the robot never moves and its status shows `error_code` 1002:** the remote's emergency stop is latched. Clear it on the remote so the Go2 stands normally, keep your hands off the sticks, then quit and start a new episode.
- **`another command source holds .../.command.lock`:** the previous move ended without a verified stop. Look at the robot first. Only if it is standing still and no session is running (`pgrep -f run_vln_supervised` prints nothing), remove the lock:

  ```bash
  rm "$GO2_WORKSPACE/code/control/data/outputs/go2_control/.command.lock"
  ```
