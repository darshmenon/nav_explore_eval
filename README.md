# nav_explore_eval

[![CI](https://github.com/darshmenon/nav_explore_eval/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/darshmenon/nav_explore_eval/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy%20%7C%20Kilted%20%7C%20Lyrical-blue)](https://docs.ros.org/)
[![License](https://img.shields.io/badge/license-Apache%202.0-green)](LICENSE)

**Use it when** your robot has explored a space on its own and you want to know how good the resulting map is, or which of two setups did better.

**What it does:** compares an exploration run with the true map and reports area covered, wall accuracy and how long each stage took. While recording it only listens to `/map` (the map being built) and `/odom` (how far the robot drove), so it works with any explorer, mapping software and robot.

**What you get back:** a table. `cov%` is area covered, `f1%` wall accuracy (0 to 100), `leak%` walls shown as open space, `t25` the seconds to reach 25 % coverage. Real output for the run shown below:

```
       label  cov%   f1%  leak%  path_m  t25%(s)  t50%(s)  t75%(s)  t90%(s)
builtin_maze  43.8  64.1    0.0    15.9      158        -        -        -
```

**First command,** using the saved result in this repo (no robot or ROS needed):

```bash
pip install nav_explore_eval
git clone https://github.com/darshmenon/nav_explore_eval && cd nav_explore_eval
nav_explore_eval compare results/builtin_maze.json
```

![Coverage of the explorable area growing over a 7-minute run, with wall F1 and false-free live](docs/demo.gif)

*A real 7-minute run: `explore:=true` on a Gazebo maze, scored against the exact ground truth built from the world file. Data: `docs/demo_run.json`, renderer: `docs/make_demo_gif.py`.*

Built alongside [rosnav](https://github.com/darshmenon/rosnav), a ROS 2 Nav2 stack with SLAM, frontier exploration and multi-robot fleets, and run on its Gazebo maze sim.

## Install

```bash
pip install nav_explore_eval      # latest main instead: pip install git+https://github.com/darshmenon/nav_explore_eval
pip install "nav_explore_eval[plot]"   # adds matplotlib, needed for `compare --png` and `report`
```

`record` and reading bags need a sourced ROS 2 environment. A pip install puts the `nav_explore_eval` command on your PATH; run it directly. The `ros2 run` form below needs the colcon build.

## Quick start

```bash
# 1. exact ground truth from your Gazebo world (no SLAM run needed); --seed = robot spawn
ros2 run nav_explore_eval nav_explore_eval truth-from-world maze.world --out maze_truth --seed 0 0

# 2. start your explorer as usual, then score it live (writes a JSON report at the end)
ros2 run nav_explore_eval nav_explore_eval record --truth maze_truth.yaml --label my_explorer --out run.json --align

# 3. compare runs side by side; --png draws a chart and needs the [plot] extra
ros2 run nav_explore_eval nav_explore_eval compare run.json other.json --png compare.png

# or score a map you already saved
ros2 run nav_explore_eval nav_explore_eval score map.yaml maze_truth.yaml --align
```

## What it measures

| Metric | Meaning |
|---|---|
| `coverage` | share of the **explorable** free space (reachable from the spawn point) the map has marked free |
| `wall F1` | precision and recall of wall cells within `--tol` metres (default 0.10) |
| `leak` (false-free) | share of real wall cells the map shows as free space, which is the dangerous error |
| `t25 … t90` | interpolated time to reach each coverage level (`-` = never reached) |
| `path_m` | distance driven, from `/odom` |

- **Auto-align** (`--align`): a SLAM map starts at the robot, not at the truth map's origin, so the tool finds the translation between the two frames by FFT correlation of the walls (the run above found a 1.5 m, 0.9 m offset). If the SLAM map also starts rotated (the robot did not face the truth map's +x), add `--rotate --max-shift 10 --max-yaw 180`; the default search is 3 m and 15 degrees.
- **Ground truth from the world file**: rasterises the box and cylinder collisions that cross the lidar height (`--z`) and counts only space reachable from `--seed` as explorable, so sealed-off rooms and the outside never count against you.

## More commands

```bash
# score a recorded rosbag2 offline (no live sim needed)
nav_explore_eval bag my_bag/ --truth maze_truth.yaml --label run1 --out run1.json --align

# repeat trials (restart the explorer before each), then mean +/- std grouped by label
nav_explore_eval record --truth maze_truth.yaml --label A --out results/A.json --align --repeat 5 --between ./restart.sh
nav_explore_eval stats results/

# one-file HTML report (needs the [plot] extra); add --map/--truth for the map-vs-truth overlay (leaks in red)
nav_explore_eval report results/ --out report.html --map slam_map.yaml --truth maze_truth.yaml

# multi-robot: merged coverage, each robot's unique share, overlap
nav_explore_eval record --robots robot1,robot2 --truth maze_truth.yaml --align
nav_explore_eval score-multi r1.yaml r2.yaml --truth maze_truth.yaml

# localisation error: compare /odom with a ground-truth Odometry topic (works for record and bag)
nav_explore_eval record --truth maze_truth.yaml --gt-odom /ground_truth/odom --align
nav_explore_eval bag my_bag/ --truth maze_truth.yaml --gt-odom /ground_truth/odom

# rotated SLAM frame: also search yaw
nav_explore_eval score map.yaml maze_truth.yaml --rotate
```

Extra run metrics: `covered_area_m2` and `efficiency_m2_per_m` (area explored per metre driven).
See [`LEADERBOARD.md`](LEADERBOARD.md) to compare runs; add yours as `results/<name>.json` in a pull request (`nav_explore_eval validate` checks it).
Combining with fault injection: [docs/integrations.md](docs/integrations.md).

## Tested on

- 2026-12-18, offline, on saved data from the [rosnav](https://github.com/darshmenon/rosnav) project: `truth-from-world` on its `maze.world` (444 x 444 cells at 0.05 m), then `score` with and without `--align` on three saved maze trial maps (`builtin_s1`, `explore_lite_s2`, `frontier_s2`).
- Known-answer checks the same day: a map scored against itself gave 100% wall F1; shifts of 1 and 2 cells (inside the 0.10 m tolerance) stayed at 100%, 3 and 4 cells dropped to about 56%; a map with its origin moved by (3, -2) m scored 6% and `align` recovered (-3.0, 2.0) exactly. `test_wall_tolerance_cliff` pins the tolerance edge.
- The three real trial maps scored 10 to 24% wall F1 after alignment (best with a 90 degree rotation). Those maps are mostly ray-traced free space with few wall cells (696 to 1130 occupied cells against 3284 in the truth), so the low score is not shown to be a tool fault.
- 2026-12-19: `bag` on a recorded Gazebo maze run (`/home/asimov/overnight/slam3d_live/rec/bag`, 217 s, `/map`, `/odom`, `/ground_truth`) with `--truth truth_maze.yaml --gt-odom /ground_truth`: 12 samples, coverage 60.0%, wall F1 43.4%; localisation ATE rmse 0.007 m (that is `/odom` against ground truth in simulation, not a SLAM pose). One bag only.
- Not run: `record` on a live robot or sim; `bag` only on the one bag above.

## Limits

- Yaw search is a coarse grid (`--max-yaw`, 1 degree steps) about the world origin, and it multiplies align time.
- `truth-from-world` reads boxes, cylinders and `.obj`/`.stl` meshes (projected triangle footprint, so concave meshes stay concave) and `.dae` meshes or face-less meshes (as bounding boxes); `<polyline>` is rasterized; heightmaps are skipped with a warning.
- Two SLAM runs of the same world can score low on wall F1 even when they look alike. Raise `--tol` when comparing runs against each other, and prefer a world-file truth.
- Multi-robot assumes all maps share one frame (each is aligned to the truth separately).
- Localisation error (ATE) pairs poses by nearest time within 0.25 s and rigidly fits the trajectory first, so it measures drift, not frame offset. It also reports translational RPE over 1 m of path (`rpe_rmse_m`), a frame-independent local drift measure. It compares `/odom` to your ground-truth topic.

## Roadmap

- more entries on the leaderboard

Build: `colcon build --packages-select nav_explore_eval`. Tests: `pip install -e ".[test]"`, then `python3 -m pytest test` (the live `record` tests run when ROS 2 is sourced). Part of a set with [nav2_doctor](https://github.com/darshmenon/nav2_doctor) and [nav2_fault_inject](https://github.com/darshmenon/nav2_fault_inject).

## Works well with

| Repo | How |
|---|---|
| [nav_bench_kit](https://github.com/darshmenon/nav_bench_kit) | repeatable runs |
| [slam_score](https://github.com/darshmenon/slam_score) | map scoring |
| [rosnav](https://github.com/darshmenon/rosnav) | exploration source |

More robotics tools and stacks: [github.com/darshmenon](https://github.com/darshmenon?tab=repositories). If this helps you, a star on the repos you use is appreciated.
