# Go2 object navigation

**"Go to the dishwasher and stop."** With one instruction and one click, a Unitree Go2 uses its front fisheye camera, LiDAR and odometry to search for a named object and approach it. In the seven successful dishwasher-search trials, the robot's head stopped 27–34 cm from the target.

Final project for COMS W4995 Deep Learning for Computer Vision, Columbia University, Fall 2026.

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

1. **See.** [LightNav-0](https://huggingface.co/LightOriginsHQ/LightNav-0), a pretrained vision-language navigation model, receives the instruction and recent camera frames. It returns a point on the target (or "not visible"), ten waypoints and possibly STOP. We use it as published; nothing is fine-tuned.
2. **Decide.** Our episode policy turns that into one move. If the target is not confirmed it turns to search. Once the same object is matched across two views (ORB/SIFT features), the robot remembers where the target is in its odometry frame, turns to face it and steps toward it, even after the object fills the view and the model stops marking it.
3. **Check.** Before every move LiDAR must show enough free space for it, and the sensor data must be fresh. Arrival is checked against LiDAR distance, because through the fisheye lens the target looks reached from 0.6–0.9 m away and the model says STOP too early.
4. **Move.** A separate executor process owns the robot for one move at a time (forward 0.15–0.60 m, turn 12–30°), stops it, verifies it is still, and releases it.

## Results on the real robot

The operator judged 30 filmed one-click runs in one home kitchen. The code changed during testing. Each report lists the revision, the software's terminal state and the operator's judgment for every counted run.

| Task | Start | Success | Report |
|---|---|---|---|
| Dishwasher, in view | 2.5 m away, facing it | 6 of 10 | [Dec 4](docs/DISHWASHER_EVALUATION_20261204.md) |
| Stove, in view | 2.5 m away, facing it | 3 of 10 (2 more partial) | [Dec 4](docs/STOVE_EVALUATION_20261204.md) |
| Dishwasher, out of view | about 60° off to the side | 5 of 5 | [Dec 5](docs/DISHWASHER_SEARCH_EVALUATION_20261205.md) |
| Dishwasher, out of view | facing away | 2 of 5 | [Dec 5](docs/DISHWASHER_SEARCH_EVALUATION_20261205.md) |

Known limits:

- The model sometimes marks the wrong object (a white cabinet or the stove as "dishwasher"), and autonomous mode trusts that mark.
- Only two facing-away runs used the final code.
- Starts more than about 2 m from the target can end short. LiDAR reports at most about 2 m of clear floor, so the remembered target position is placed too near, and a model STOP can then end the run early. A check run of this cleaned code on 2026-12-13 stopped about 0.9 m short from a 2.9 m start, and reached 0.3 m from a 1.9 m start.

## Try it without a robot

The whole software path (web application, episode policy, executor process) runs with a synthetic camera scene, synthetic LiDAR and a mock robot. No GPU, model weights or robot are needed. Python 3.10 or newer, macOS or Linux (developed on Python 3.12).

```bash
git clone https://github.com/binbin-ovo/Go2_Navigation_Finalized.git
cd Go2_Navigation_Finalized
python3 -m venv .venv && source .venv/bin/activate
python -m pip install -e ".[test]"
```

**Scripted episode in the terminal** (about 10 s). It searches for a synthetic chair, approaches it and stops. Choose a fresh output directory for each run.

```bash
python scripts/demo_vln_supervised_mock.py --five-move-episode --autonomous --output /tmp/go2_demo
```

```text
move 1: SEARCH   left    requested 0.52 rad, measured 0.35 rad
move 2: APPROACH left    requested 0.34 rad, measured 0.17 rad
move 3: APPROACH forward requested 0.18 m, measured 0.08 m
...
outcome: MODEL_STOPPED_ARRIVAL_UNVERIFIED (remembered_target_within_step_resolution) after 6 moves
```

**The same episode in the browser.** Start the site, open the printed `http://127.0.0.1:8765/` address, type `chair` and a name, tick the two boxes and press **Authorize episode**:

```bash
python app.py --mode five-move
```

See [The web interface](#the-web-interface) below for what the page shows.

**Tests** (about one minute):

```bash
pytest -q
```

On December 14, 2026, a fresh Python 3.12.11 environment on Apple silicon passed 421 tests. The other 29 checks require optional libraries, the project's model runtime, private recordings or a robot. The scripted demo completed six mock moves and ended with `MODEL_STOPPED_ARRIVAL_UNVERIFIED`.

The public LiDAR adapter tests use synthetic points. To verify the calibrated transform against the original firmware scan pair, set `GO2_TEST_LIDAR_PAIR` to the private `.npz` file on the recording workstation.

The mock scene and robot response are invented. They show how decisions flow through the software, not how well the robot navigates; the results above are from the real robot.

## The web interface

Every session, mock or real, is run and watched from one local web page. It is the operator's control panel and the record of what the robot saw and decided.

![The page after a mock episode: status bar, the list of moves, and the image behind each decision with the model's mark](docs/website_mock_episode.png)

- **Status bar:** model state, camera age, memory and disk, so a stalled sensor is visible at once.
- **Episode controls:** start the episode, and **STOP EPISODE** at any time. On the robot, `--autonomous` reduces this to a single **Start autonomous navigation** button.
- **Move log:** each turn and step with what was requested and what the robot measured, and the final outcome.
- **Decision images:** the exact camera image behind every decision, with the model's mark on the target, so a wrong-object mark can be seen afterwards.
- **Live panels:** the latest camera image, the model's mark, its proposed path, and a top-down LiDAR view with the robot's pose.

`python app.py` without `--mode` opens the observation page instead: live panels and model proposals for any typed target, with no ability to move the robot. The mode menu at the top switches between the two. The page is served on the local machine only and every command needs a per-session token.

## Run it on a real Go2

The physical demonstration uses the team's configured Go2 workstation, including a separately maintained controller, the validated LightNav runtime and robot-specific calibration evidence. The operator procedure lists those prerequisites. [Run a hardware session](docs/RUN_A_SESSION.md).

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
| `tests/` | Over 400 tests that run without a robot. |

This submission is based on revision `b0b770b65f3c3f924103edcd530fc341c3e6510c` of the team's private development repository, `binbin-ovo/Go2_Navigation`. Short revision IDs in the evaluation reports refer to that repository. It also holds the earlier tracking, forecasting and simulation experiments. The public checkout contains the navigation policy, web application, executor, tests and synthetic demo.

## Acknowledgements

- [LightNav-0](https://huggingface.co/LightOriginsHQ/LightNav-0) by LightOrigins, used as a pretrained model.
- [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python) for the Go2 interface.
