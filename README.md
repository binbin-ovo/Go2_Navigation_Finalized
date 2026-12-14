# Go2 object navigation

**"Go to the dishwasher and stop."** A Unitree Go2 uses its front fisheye camera, LiDAR and odometry to search for a named object, turn toward it and approach it in bounded steps.

## How it works

Each cycle the robot stands still, looks, decides one short move, makes it, and looks again.

```mermaid
flowchart LR
  CAM[Front camera] --> MODEL[LightNav-0<br>marks the target, proposes a path]
  MODEL --> POLICY[Episode policy<br>search turn, facing turn or forward step]
  LIDAR[LiDAR and odometry] --> GUARDS[Guards<br>free space, pose, timing]
  LIDAR --> POLICY
  POLICY --> EXEC[Executor<br>one bounded move, verified stop]
  GUARDS --> EXEC
  EXEC --> CAM
```

1. **See.** LightNav-0 takes the instruction and recent camera frames. The pretrained model predicts a target point or an absence signal, a sequence of ten waypoints and a possible STOP.
2. **Decide.** The episode policy chooses one move. While the target is unconfirmed, the robot turns to search. Once ORB or SIFT features match the target across two views, the policy stores its estimated position in the odometry frame. The robot can then face and approach that position even if the target fills the image and the model stops marking it.
3. **Check.** Before each move, the sensor data must be fresh and LiDAR must show enough free space. The policy also uses LiDAR clearance to check whether a model STOP is consistent with being close to the target.
4. **Move.** A separate executor process owns the robot for one move at a time (forward 0.15–0.60 m, turn 12–30°), stops it, verifies it is still, and releases it.

## Navigation limits

- **Target identity.** Autonomous mode accepts the model's target mark. A visually similar cabinet or appliance can draw the robot toward the wrong object.
- **Stopping distance.** The forward-clearance estimate covers about 2 m. When a target is farther away, the policy can place its remembered position too close and stop short.

## Try it without a robot

The web application, episode policy and executor run on a CPU with synthetic camera and LiDAR inputs, scripted model predictions and a mock robot. Use Python 3.10 or newer on macOS or Linux. Clone this repository using the URL in GitHub's **Code** menu, then run these commands from the repository root.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e ".[test]"
```

**Terminal demo.** The robot searches for a synthetic chair, approaches it and stops. Choose a fresh output directory for each run.

```bash
python scripts/demo_vln_supervised_mock.py --five-move-episode --autonomous --output /tmp/go2_demo
```

The terminal prints the requested and measured move at each step and the reason the episode ended.

**Browser demo.** Start the site and open the local address it prints. Enter `chair` as the target and `demo` as the operator label, check both boxes and select **Authorize episode**.

```bash
python app.py --mode five-move
```

**Automated tests**

```bash
pytest -q
```

The offline suite covers sensor decoding, navigation decisions, motion guards and the mock executor. Optional checks use the LightNav runtime, recorded inputs or robot hardware. To check the LiDAR transform against a firmware scan pair, set `GO2_TEST_LIDAR_PAIR` to its local `.npz` path.

## The web interface

The local web page shows sensor inputs while it waits for a target. During an episode, it displays the model's proposals and records each requested and measured move.

- **Status bar:** model state, camera age, memory and disk, so a stalled sensor is visible at once.
- **Episode controls:** start the episode, and **STOP EPISODE** at any time. On the robot, `--autonomous` reduces this to a single **Start autonomous navigation** button.
- **Move log:** each turn and step with what was requested and what the robot measured, and the final outcome.
- **Decision images:** the exact camera image behind every decision, with the model's mark on the target, so a wrong-object mark can be seen afterwards.
- **Live panels:** the latest camera image, the model's mark, its proposed path, and a top-down LiDAR view with the robot's pose.

`python app.py` without `--mode` opens the observation page instead: live panels and model proposals for any typed target, with no ability to move the robot. The mode menu at the top switches between the two. The page is served on the local machine only and every command needs a per-session token.

## Run it on a real Go2

Hardware operation requires a configured Go2 workstation, the separate motion controller, the LightNav runtime and robot-specific calibration. Follow the operator procedure before launching a session. [Hardware setup and operating instructions](docs/RUN_A_SESSION.md).

```bash
GO2_SUPERVISED_LIVE=1 python app.py supervised --live-exclusive --autonomous --target dishwasher
```

## Where to read the code

| File | What it does |
|---|---|
| [`app.py`](app.py) | Entry point: mock site, robot run, run report. |
| [`src/go2_perception/navigation.py`](src/go2_perception/navigation.py) | The decision policy. `select_action` chooses search or approach; `anchor_step` and `anchor_turn` walk to the remembered target position. Start here. |
| [`src/go2_perception/vln/five_move.py`](src/go2_perception/vln/five_move.py) | The episode state machine: observe, decide, dispatch one move, track it, repeat until arrival or a limit. |
| [`src/go2_perception/vln/episode_grounding.py`](src/go2_perception/vln/episode_grounding.py) | Checks that the object marked in a new view is the same one as before (ORB/SIFT matching). |
| [`src/go2_perception/vln/motion_profile.py`](src/go2_perception/vln/motion_profile.py) | Step and turn sizes, speeds and the robot's body dimensions. |
| [`scripts/lightnav_worker.py`](scripts/lightnav_worker.py) | Runs LightNav-0 in its own process and Python environment. |
| [`hardware/supervised_guards.py`](hardware/supervised_guards.py) | Read-only LiDAR and odometry checks: forward clearance, turning space, pose, camera timing. |
| [`src/go2_perception/vln/supervised_executor.py`](src/go2_perception/vln/supervised_executor.py) | Executes one move, verifies the stop and releases the robot. |
| [`src/go2_perception/sensors.py`](src/go2_perception/sensors.py), `scripts/go2_*_bridge.py` | Camera (RTP/H.264) and LiDAR/odometry (DDS) reception. |
| `src/go2_perception/vln/episode_app.py`, `supervised_app.py`, `interactive_*.py` | The local web page, its server and the run recorder. |
| `src/go2_perception/vln/shadow*.py` | Model request plumbing: frame history, preprocessing, worker process. "Shadow" is the historical name for running the model without control. |
| `tests/` | Offline tests for the application, model interface, sensor adapters and executor. |

## Acknowledgements

- [LightNav-0](https://huggingface.co/LightOriginsHQ/LightNav-0) by LightOrigins, used as a pretrained model.
- [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python) for the Go2 interface.
