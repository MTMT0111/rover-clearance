# Two-rover braking and detour trials

The experiment runs two differential-drive models on a flat, rigid plane in Gazebo Classic. It checks two outcomes independently. Did the sampled chassis gap stay above 10 cm? Did B reach the proposed inspection pose?

| Trial | B after reaching the anchor | Stop threshold | Replay requirement |
| --- | --- | ---: | ---: |
| `direct` | Drive towards inspection | 10 cm | > 10 cm |
| `guarded` | Follow the same approach | 14 cm | > 10 cm |
| `detour` | Reverse to x = 0.60 m, drive north, then east | 10 cm | > 10 cm |

Each route starts with a fresh server. Both vehicles drive east from (0.60, 0.20) and (0.40, −0.50) m to the [LCOS-R work positions](https://github.com/MTMT0111/lcosr-lunar-construction-system/blob/main/src/lcosr_multi_robot/config/role_goal_rules.yaml) at (1.20, 0.20) and (1.00, −0.50) m. A then holds its position. B aims for (1.20, 1.00) m with zero yaw. This candidate moves the original inspection goal 0.50 m north. Both chassis start with a 38 cm gap.

The [world generator](scene.py) uses the [LCOS-R dimensions](https://github.com/MTMT0111/lcosr-lunar-construction-system/blob/main/src/lcosr_description/urdf/lcosr_diff_drive.urdf.xacro) for the 12 kg, 0.45 × 0.32 × 0.15 m chassis, 0.28 m wheel track and 0.06 m wheel radius. It uses two sliding support spheres for stability in reverse. These simplified models omit sensors, manipulators and lunar terrain. ODE integrates wheel motion and contact. The control loop commands wheel drives via velocity topics and never writes model poses.

## Recorded data

The [three-route job](https://github.com/MTMT0111/rover-clearance/actions/runs/52551224314) used [this source](https://github.com/MTMT0111/rover-clearance/tree/d217a02744930fd74ebea0e7a9fdf6f8fa14b75f/experiments/gazebo). The [archive](../../examples/gazebo) contains the unmodified synchronized CSVs, commands and trial summaries. The [earlier pilot](https://github.com/MTMT0111/rover-clearance/actions/runs/52550013322) covered two routes. Its data is separate from the three-route comparison.

The [offline checks](../../tests/test_recorded.py) replay each controller decision against the logged commands, including the second of braking observations. Generate a new figure from the repository root with `python -m experiments.gazebo.figure examples/gazebo measured.svg`. Arrival uses the final pose of B. A green clearance value alone does not imply arrival.

## Run in a dedicated container

Use the [Humble workflow](../../.github/workflows/paired.yml) or a fresh `ros:humble-ros-base-jammy` container with this repository as its working directory. Use a simulation-only environment. The script isolates discovery on localhost, assigns separate ROS domain IDs and names each pair of command topics with a new random namespace.

```bash
apt-get update
apt-get install -y --no-install-recommends ros-humble-gazebo-ros-pkgs ros-humble-rmw-cyclonedds-cpp
source /opt/ros/humble/setup.bash
bash experiments/gazebo/run.sh "$PWD/trials"
```

The runner checks each trial's work poses, first braking decision, arrival and clearance. Its expected result is an intentional clearance failure for `direct`, a guarded stop short of inspection and a completed detour. Changing an outcome fails the experiment check. The separate replay command below returns **1** if any route violates the 10 cm threshold.

```bash
python3 -m rover_clearance trials/{direct,guarded,detour}.csv --margin 0.10 --json
python3 -m experiments.gazebo.verify trials
```

## Read the artifact

- `source.txt` and `packages.tsv` identify the code and installed simulator packages. Each route folder preserves its `pair.world`, `server.log`, full received `odometry.jsonl` and planar `raw.csv`.
- Gazebo's differential-drive plugins publish world poses at 50 Hz on the same simulation clock. Only exactly matching header timestamps enter the controller and the top-level replay CSVs. Recording starts after the initial settling period. A gap above 200 ms invalidates the trial.
- `commands.csv` pairs each observation with the commands it triggered. The controller latches zero velocity on the first threshold crossing or arrival, then records one more simulated second. The minimum can occur **after** the stop request.
- `trial.json` distinguishes the stop reason, distance to the goal and clearance outcome. `report.json` and `clearance.svg` compare the three runs. Timestamps in the raw logs are absolute simulation times. Replay times and `stop_request_s` are relative to the first scored sample.

The terminal check allows 3 cm position and 0.08 rad heading error after settling. A margin violation alone does not imply physical contact. The replay evaluates rectangular footprints at sampled poses. A single run on each route cannot establish a reliable braking distance on hardware.
