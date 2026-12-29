# Rover clearance

[![Clearance checks](https://github.com/MTMT0111/rover-clearance/actions/workflows/checks.yml/badge.svg)](https://github.com/MTMT0111/rover-clearance/actions/workflows/checks.yml) · [中文说明](README.zh-CN.md) · [Geometry](rover_clearance/geometry.py) · [Time alignment](rover_clearance/replay.py) · [Tests](tests/)

**Can a rover reach inspection while keeping a 10 cm gap?** In Gazebo, braking earlier kept the two chassis apart by at least 12.05 cm but left B 1.33 m short of its goal. Only the detour passed both checks.

![Three Gazebo paths. Direct drops inside the 10 cm limit, guarded stops short, and detour reaches the target.](docs/gazebo.svg)

| Measured route | Stop requested | Minimum gap | Gap > 10 cm | Reached target |
| --- | ---: | ---: | --- | --- |
| [Direct](examples/gazebo/direct.csv) | 7.54 s | 8.11 cm | No | No |
| [Early braking](examples/gazebo/guarded.csv) | 7.32 s | 12.05 cm | Yes | No |
| [Detour](examples/gazebo/detour.csv) | 25.16 s | 21.95 cm | Yes | Yes |

Both differential-drive models first approach their work positions. A then holds while B heads to the proposed inspection point. The direct controller requested a stop at 9.99 cm. The gap continued shrinking for 0.20 s. Raising the trigger from 10 to 14 cm prevented a threshold violation in this trial. Neither approach recorded overlapping footprints.

[Run and logs](https://github.com/MTMT0111/rover-clearance/actions/runs/52551224314) · [World and controller](experiments/gazebo/) · [Paired poses and commands](examples/gazebo/) · [Replay tests](tests/test_recorded.py)

### Replay the simulation with Python 3.10+

```bash
python -m experiments.gazebo.figure examples/gazebo measured.svg
python -m unittest discover -s tests -v
```

Use a new SVG filename. The standard library is sufficient for replay. Each route was driven once with simplified LCOS-R-sized vehicles on a flat plane. The 2,154 pose pairs use matching world-frame timestamps, 20 ms apart. Interpolating at 10 or 5 ms retained all three minima. Sampling cannot certify continuous clearance or predict braking distances on a physical rover.

## Synthetic reference without braking

Two idealized routes finish with the same 48 cm gap. One passes straight through the other rover. The same replay tool finds the smallest sampled clearance between their rectangular footprints.

![Synthetic LCOS-R paths and signed clearance over time. The direct route overlaps by 29.84 cm. The detour keeps at least 21.50 cm at the sampled poses.](docs/comparison.svg)

### Reproduce the synthetic comparison

Python 3.10+ with the standard library. Run from the repository root.

```sh
python -m rover_clearance examples/detour.csv --json
python -m unittest discover -s tests -v
python -m rover_clearance examples/direct.csv examples/detour.csv --svg comparison.svg
```

**The last command intentionally exits 1** and writes the figure. The paths are synthetic. No Gazebo run or physical trial is implied.

| Input | Duration | Samples | First minimum | Signed gap |
| --- | ---: | ---: | ---: | ---: |
| [Direct](examples/direct.csv) | 14 s | 281 | 6.45 s | −29.84 cm |
| [Detour](examples/detour.csv) | 19 s | 381 | 6.70 s | +21.50 cm |

The [LCOS-R chassis](https://github.com/MTMT0111/lcosr-lunar-construction-system/blob/main/src/lcosr_description/urdf/lcosr_diff_drive.urdf.xacro) measure 0.45 × 0.32 m. A stays at (1.20, 0.20) m. B moves from the [anchor pose](https://github.com/MTMT0111/lcosr-lunar-construction-system/blob/main/src/lcosr_multi_robot/config/role_goal_rules.yaml) (1.00, −0.50) to a **proposed** inspection pose (1.20, 1.00). The configured inspection pose at y = 0.50 m already overlaps A by 2 cm at zero yaw. [Static tests](tests/test_geometry.py) check both endpoints.

Both traces turn in place. The direct route points B toward the candidate and drives straight. The detour backs up to x = 0.60 m, turns north, drives past A, then turns east and finishes at the same pose. The first sampled overlap on the direct route occurs at 4.65 s.

## Check another pair

Each UTF-8 CSV contains the two rover IDs `A` and `B`. Use this exact header. Positions are chassis centres in the same planar frame. Yaw is positive counterclockwise from +x. Both streams must share a clock.

```csv
time_s,rover,x_m,y_m,yaw_rad
0,A,1.2,0.2,0
0,B,1,-0.5,0
1,A,1.2,0.2,0
1,B,1,-0.5,0.48
```

| Option | Default | Meaning |
| --- | --- | --- |
| `--size-a L W`, `--size-b L W` | 0.45 0.32 | Length along heading and lateral width in metres |
| `--step` | 0.05 s | Maximum replay interval. All input timestamps in the shared window are included |
| `--max-gap` | 1 s | Reject longer intervals in either source stream |
| `--trim` | off | Allow unequal start or end times, evaluating only their intersection |
| `--margin` | 0 m | Required clearance. Contact or equality fails |
| `--json`, `--svg FILE` | off | Machine-readable summary and optional plot at a new file path |

Exit **0** means every sample clears the margin. **1** means at least one violation. **2** means invalid input or an I/O error. JSON reports the first minimum, both poses, violation count and first violation time. Times are seconds from the analyzed start, preserved separately as `start_ns`.

## Assumptions and limits

- Supply at least two strictly increasing timestamps per rover in [0, 10¹⁰) seconds with up to nine decimal places. Each run allows 200,000 source poses per rover and 200,000 replay samples. Use local coordinates and yaw within ±10⁶. Dimensions range from 10⁻⁶ to 10⁶ m.
- Positions interpolate linearly and yaw follows the shorter arc. Exactly half a turn goes clockwise. There is no extrapolation. Both streams need a positive shared duration. Clock drift and coordinate transforms must be handled upstream.
- Positive clearance is the shortest Euclidean distance between rectangles. A negative value gives the signed minimum translation to separate them along a separating axis. Gaps are rounded to 12 decimal places in metres. Values within 10⁻⁹ m above the margin also fail.
- **A pass covers the sampled poses only.** The [crossing test](tests/test_replay.py) shows how a coarse step can miss an overlap. Wheels, terrain, sensor uncertainty and vehicle dynamics are outside this 2D model.
