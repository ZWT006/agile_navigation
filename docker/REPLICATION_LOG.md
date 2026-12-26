---
venue: IROS
year: 2024
repo: ZWT006__agile_navigation
url: https://github.com/ZWT006/agile_navigation
commit: bc63aa2
paper: "Agile and Safe Trajectory Planning for Quadruped Navigation with Motion Anisotropy Awareness"
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/Dockerfile.gazebo, docker/run_gazebo.sh, docker/start_robot.py, docker/run_demo.sh, docker/place_robot.py, docker/slow_clock.py, docker/monitor.py, docker/summary.py, docker/launch/corridor.launch, docker/launch/gazebo.launch
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: bundled (corridor map image; one recorded run of the authors in the git history)
demo: "Unitree A1 in Gazebo with the authors' legged_control fork and this planner, through the corridor map of Table I (docker/Dockerfile.gazebo); a lighter demo closes the loop with the authors' fake_robot node (Dockerfile)"
run_command: "docker build --target planner -t agile_navigation:planner . && docker build -f docker/Dockerfile.gazebo -t agile_navigation:gazebo . && docker run --rm agile_navigation:gazebo"
result: partial
result_detail: "Table I in Gazebo: 10/10 runs reach the goal, 46.5-201 s (median 57 s) vs 40.1 s in the paper; max speed 1.55-1.78 vs 1.68 m/s; only 2/10 within 25% of the paper, own criterion fails; time in motion 40-50 s, the rest is waiting for replanning; baseline (111.1 s) not run"
fixes: "devices.xacro of legged_control and one corridor launch file taken from the git history at build time; matplotlibcpp.h added; legged_hw built first (undeclared dependency); ROS apt source and key replaced; headless launch files; gait sent through the OCS2 keyboard node; fake_robot shielded from empty paths, on which it crashes"
image_size: 4.44 GB (planner), 5.78 GB (with Gazebo and OCS2)
build_minutes: "11 (planner) + 38 (OCS2, legged_control), 2 jobs, loaded machine"
work_minutes: "249, 34 of them waiting for another job"
date: "2026-12-24"
---

## Summary

The repository is a ROS 1 planner for quadruped robots. A lazy kinodynamic PRM finds a path in x, y and yaw; a QP and then a
nonlinear optimisation (NLopt) smooth it, with a penalty on an ellipse of body velocities, because a quadruped walks faster forward
than sideways (the "motion anisotropy" of the title). The paper's quantitative result without a real robot is Table I: a Unitree A1
in Gazebo crosses an obstacle corridor in 40.1 s, against 111.1 s for the CHAMP + OMPL baseline.

That experiment runs here with the authors' planner, their controller fork, their map and the start and goal of a run they recorded. The A1 walks through the
corridor in all ten Gazebo runs without falling, at up to 1.55 to 1.78 m/s (paper: 1.68). The travel times are 46.5 to 201 s, median 57 s; the paper
reports 40.1 s. Only 2 of 10 runs are within 25% of the paper, so the pass criterion written before the first build **fails**. The difference is standing time: the
planner rejects most of its own smoothed paths and the robot waits. (Later runs on a faster computer: 6 of 11 pass, see "Test of this branch".) While it moves, it needs 40 to 50 s, as in the paper. In one of the ten runs the
body would have hit a wall. An older recorded run of the authors took 48.8 s.

The other tables and figures need the real robot (Table II, Fig. 5, Fig. 6). The baseline of Table I is not in the repository and was
not run.

## Repository

- **Branch and commit.** `release` is the default branch and the one the README names. Its tip `bc63aa2` (2024-03-15, the day of
  the arXiv version) was used. `master` (2023-12-21) is an ancestor of it with more launch files; `develop` (2023-12-14) also has
  planned trajectories from the authors' MATLAB code.
- `lazykinoprm` (search), `nontrajopt` (QP with OSQP, nonlinear problem with NLopt MMA), `fast_navigation` (10 Hz planner node,
  `fake_robot`), `grid_path_searcher` (turns a map image into the point cloud the planner sees around the robot).
- The controller is in another repository of the authors, `ZWT006/legged_control`, branch `tracking` (`4d0ec95`), on top of OCS2.
- **The corridor of Table I.** The paper gives no start, goal or file name. The map `fake_corridor.png` (40 m x 8 m) and the launch files
  `corridor_*.launch` point to it, but the authors deleted those launch files, in this repository (`61c2935`) and in legged_control
  (`6e9cb09`). The mesh of the Gazebo corridor was never published; the README runs an empty Gazebo world, and the walls exist only in
  the planner's map.
- **A recorded run of the authors.** Commit `fb38a63` (2023-12-21) contains `fast_navigation/datas/realworld_odom.csv`: the robot goes
  through this corridor (apparently in simulation: the file name says "realworld", but the coordinates fit this map) from (17.73, 0.06) to (-17.61, 0.10) in 48.8 s, 39.3 m. The start, the goal and the direction used here come from
  it. Its minimum distance to an obstacle (0.20 m) also shows that it did not use the 0.45 m inflation of `corridor_swift_planner.launch`;
  the 0.075 m of the release's `swift_planner.launch` fits, and that is the configuration used here, with the paper's reference speeds
  (1.5 m/s, 1.0 rad/s) and a 6.5 m perception window (paper: 6 m).

## Steps

1. Read the paper (arXiv 2403.10101), the three branches and the history. No table can be recomputed from files alone; Table I can be
   run in simulation.
2. **Pass criterion, written before the first build:** goal reached (the planner's own test, 3 cm and 5 deg), no pose inside an obstacle, time
   within 25% of 40.1 s and mean speed within 25% of 1.0024 m/s; an experiment passes when most of its runs do (4 of 5). These thresholds
   were never changed. The start and goal, the operator rule and the configuration did change during the work, each time with a dated note; all
   runs are in the table of the Result section.
3. **Planner image.** The base image points to `snapshots.ros.org`; replaced by `packages.ros.org`. OSQP 0.6.3 and NLopt 2.7.1 as in the README,
   osqp-eigen 0.8.0 (the README gives no version). Two test programs include `matplotlibcpp.h`, which the README does not mention. Everything
   then compiled without source changes.
4. **Kinematic runs.** The first loops used the authors' `fake_robot` node, which jumps to the next pose of the planner's output. What was learnt:
   - Most smoothed paths are rejected. The search finds a path almost every time, but the planner refuses the smoothed one: 67 to 99% of the
     attempts, depending on the settings. (Corrected: this log first named the collision check as the reason. Almost all of them exceed the
     acceleration limit, see "Test of this branch".) After four refusals in a row the
     planner prints `Your can reset goal` and waits. The authors' changelog also reports a QP success of about 50%.
     My first explanation (an inaccurate QP solution) was wrong: the QP meets the waypoints within 3 mm (median).
   - So an operator is needed. `docker/monitor.py` sends the same goal again when the planner asks for it, or when the robot has stood still for 3 s.
   - `fake_robot` crashes (segmentation fault) on the empty path that the planner publishes when it brakes; `docker/place_robot.py` filters it.
   - On this machine the planner did not keep its 10 Hz (load 13 to 18 on 8 threads). With the simulated clock at 0.3 of real time
     the same setting went from 184 s to 83-106 s. All later runs use 0.3.
   - `fake_robot` is a poor stand-in for time measurements: it advances about 0.04 m per 0.1 s although the planned speed is above 1 m/s. Probably
     it is always more than 3 cm off the freshly optimised path, so it only receives the first small step back to it (not confirmed).
5. **Gazebo image.** OCS2 at its commit of 2023-10-02, the pinocchio and hpp-fcl forks, and `legged_control` (`tracking`). Two defects of the released
   controller had to be worked around, without editing its files:
   - `robot.xacro` includes `devices.xacro`, which the commit "delete test files" (`6e9cb09`) removed: the README's first command cannot work.
     The file is restored from the previous commit.
   - `legged_controllers` includes a message header of `legged_hw` without declaring the dependency, so the README's "simulation only" build stops with
     `fatal error: legged_hw/LeggedHWState.h: No such file or directory`. `legged_hw` is built first.
6. **Gazebo runs.** In the first two starts the robot collapsed (one fall within 2 s of the goal message; the other start was cut by my time limit). That was my error: OCS2 receives the gait over UDPROS only, a Python
   publisher cannot send it, and the robot was asked to walk while standing. The gait now goes through the OCS2 keyboard node, as in the
   README (`flying_trot`). After that the robot walked in every run.
7. The evaluator was checked on the authors' recorded run: 48.8 s, 39.3 m, no collision (third line of the table below).

## Result

**Table I, Gazebo.** Paper numbers, the authors' recorded run (computed with `docker/monitor.py`), and the runs made here (paper's reference
speeds, release settings, Gazebo at 0.3 of real time):

| run | time (s) | mean speed (m/s) | mean yaw rate (rad/s) | max speed | max yaw rate | path (m) | min. distance to a wall (m) | body over a wall | time in motion (s) | result |
|---|---|---|---|---|---|---|---|---|---|---|
| paper, proposed | 40.1 | 1.00 | 0.57 | 1.68 | 3.07 | - | - | - | - | - |
| paper, baseline (CHAMP) | 111.1 | 0.25 | 0.09 | 0.60 | 0.78 | - | - | - | - | not run |
| authors' recorded run, 2023-12-21 | 48.8 | 0.81 | 0.22 | 1.37 | 1.33 | 39.3 | 0.20 | 0% | - | reached |
| G1 | 71.6 | 0.61 | 0.15 | 1.69 | 0.95 | 43.9 | 0.15 | 0% | 45.6 | reached, fail |
| G2 | 62.3 | 0.71 | 0.19 | 1.58 | 1.52 | 44.1 | 0.16 | 1% | 50.4 | reached, fail |
| G3 | 51.1 | 0.81 | 0.22 | 1.77 | 1.58 | 41.4 | 0.17 | 0% | 46.5 | reached, fail |
| G4 | 46.5 | 0.88 | 0.19 | 1.64 | 1.63 | 40.7 | 0.13 | 2% | 40.5 | reached, pass |
| G5 | 49.0 | 0.80 | 0.18 | 1.55 | 1.23 | 39.1 | 0.19 | 0% | 44.2 | reached, pass |
| H1 | 61.0 | 0.66 | 0.16 | 1.63 | 1.14 | 40.3 | 0.22 | 0% | 44.2 | reached, fail |
| H2 | 82.7 | 0.51 | 0.14 | 1.55 | 1.23 | 41.8 | 0.07 | 29% | 45.7 | reached, fail |
| H3 | 201.0 | 0.24 | 0.08 | 1.52 | 1.66 | 47.3 | 0.15 | 1% | 50.2 | reached, fail |
| H4 | 53.8 | 0.77 | 0.22 | 1.67 | 2.67 | 41.2 | 0.15 | 0% | 42.3 | reached, fail |
| H5 | 52.8 | 0.77 | 0.20 | 1.78 | 2.08 | 40.6 | 0.15 | 1% | 46.9 | reached, fail |

G and H are the same experiment. G was the declared one (criterion: 4 of 5 runs). H repeats it on the image rebuilt from the final files, and was declared before
it started. **The criterion fails in both: 2 of 5 and 0 of 5.** All ten runs reach the goal; the median time is 57 s, and nine of ten are faster than the 111.1 s
the paper gives for the baseline.

**One more run by the reviewer** (same image and command, `RUNS=1`): goal reached in 65.0 s, 0.64 m/s, max 1.59 m/s, no contact, again outside the 25%. It is not counted in the
table. Path, time in motion and body overlap of the ten runs were also recomputed from the saved trajectories with a separate script, with the same results.

The extra time is standing time. "Time in motion" (my measure, added after the runs: the robot moved more than 5 cm in the last 0.5 s) is 40 to 50 s in all
ten runs, with a mean speed in motion of 0.86 to 1.01 m/s, close to the paper's 40.1 s and 1.00 m/s. The rest is waiting while smoothed paths
are rejected: 4277 of 4376 in the ten runs. In H3 this lasted about 150 s at the first obstacle.

"Body over a wall" is the largest share of the body rectangle (0.50 x 0.30 m) that lies on an obstacle of the map. The criterion only looks at the centre
of the body. In H2 the share is 29%: with physical walls that run would have been a collision. In five other runs a corner grazes a wall by up to 2%.

The speeds are computed over windows of 0.3 s; the paper does not say how it computes them, so the maxima are only roughly comparable. "Distance to
a wall" is from the centre of the body to the nearest obstacle pixel; the walls are not physical. In H4 the body dropped to 0.17 m for a moment, and the
robot recovered.

**Kinematic runs** (`fake_robot`; authors' start and goal unless stated). They show that the planner gets through the corridor, not how fast a robot would be:

| runs | setting | reached the goal | time (s) | accepted / rejected smoothed paths |
|---|---|---|---|---|
| E, 5 runs | release settings, 1.5 m/s, clock 0.3x | 4 of 5 | 83 to 106 (run 5: stuck, 230) | 43 / 4623 |
| final image, 1 run | as E (default of `docker run`) | 1 of 1 | 114 | not counted |
| F, 5 runs | release settings and speeds (1.2 m/s, 1.2 rad/s), clock 0.3x | 5 of 5 | 99 to 114 | 47 / 102 |
| C, 1 run | release settings, 1.5 m/s, real time | 1 of 1 | 184 | 8 / 447 |
| kin5, 3 runs | corridor settings of Dec. 2023, from x = -18 to 18, real time | 1 of 3 | 112 (two stopped at 150) | 51 / 571 |
| out0 to out3, 1 run each | first trials (frame shifted by 18 m in out0 to out2; at most 5 goals in out0) | 0 of 4 | 11 to 150 | 72 / 1785 |

All fail the criterion. In out3 and the second kin5 run, `fake_robot` had crashed, so those two say nothing about the planner. At 1.2 m/s about a third of the
smoothed paths is accepted, at 1.5 m/s 4% (runs E1 to E4; E5 alone has 3579 rejections; Gazebo runs: 2%). The reason is the acceleration limit of 2.8 m/s²
(see "Test of this branch").

**Optimisation rate.** The paper claims real-time optimisation at 10 Hz. NLopt runs with a limit of 0.09 s in the release settings; in the
Gazebo runs the median call took 91 to 94 ms and 83 to 99% of the calls ended within 100 ms, mostly stopped by that limit. In runs F the median was 31 to 61 ms.

**Trajectories bundled in `develop`** (MATLAB results of the authors, maps 13 to 18): the optimised path with the
ellipse term is shorter in time than the searched one on four of the six maps, by 1 to 4%, equal on map 18 and 15% longer on map 16. On maps 14 to 16 about half or more of the samples of every
method exceed an ellipse of 2 x 1 m/s; which limits the authors used there is not stated.


## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ZWT006__agile_navigation.git
cd ZWT006__agile_navigation            # this fork branch needs the full git history
# Gazebo, the experiment of Table I (about 45 min of build with 2 jobs, 6 GB of RAM; 4 to 14 min per run)
docker build --target planner -t agile_navigation:planner .
docker build -f docker/Dockerfile.gazebo -t agile_navigation:gazebo .
mkdir -p out && chmod 777 out
docker run --rm --cpus=2 --memory=6g -e RUNS=5 -v "$PWD/out:/out" agile_navigation:gazebo
# planner only, with the authors' fake_robot
docker build -t agile_navigation:demo .
docker run --rm --cpus=2 -e RUNS=5 -v "$PWD/out:/out" agile_navigation:demo
```

Use `-e RTF=1` (Gazebo) or `-e SIM_RATE=1` (planner only) on a fast, idle machine. Each run writes its trajectory (`.csv`), its numbers (`.json`) and
the node output (`.log`) to `/out`.

## Limitations / notes

- **Partial, not success:** the criterion fails. The paper's own simulation runs with the authors' planner and controller, but the times are longer than in Table I, the
  baseline was not run, and the start and goal come from a recorded run, not from the paper.
- The robot stands still while the planner searches again after a rejected path, so the travel time depends on luck and on the CPU: 46.5 to 201 s for the same task. H ran on a quieter machine (load 2 to 8) than G (4 to 39) and was not faster. The paper gives one
  number and does not say how many runs it comes from.
- The goal is sent again automatically (37 to 379 times per Gazebo run). A person with RViz would have to click. The paper does not mention
  this.
- Table I: 40.1 s is 36% *of* the baseline's 111.1 s, a reduction of 64%, not "by 36%" as the text says. Also, 1.0024 m/s x 40.1 s is 40 m, but
  0.2468 m/s x 111.1 s is only 27 m: the two methods did not travel the same path length, and the corridor is given as 30 m x 8 m while the map is 40 m long.
- Fig. 5 (optimised 12 s, searched 21.26 s) was not reproduced: it is a real-robot experiment. Its own plots end at about 13 s for both trajectories.
- As in the README, the planner gets the ground-truth pose of Gazebo (`/ground_truth/state`); no SLAM is involved.
- For the maintainers: `robot.xacro` needs `devices.xacro`; `legged_controllers` should depend on `legged_hw`; `fake_robot` should check the length of the path;
  `fast_navigation/datas/` has to exist for the planner to write its result files.
- For other replications with OCS2: a gait published from Python on `*_mpc_mode_schedule` is silently ignored (the subscriber is UDPROS only).

## Test of this branch

Second computer (16 threads, shared with other jobs), 26 December 2026. Both images were built again (planner 5 min, Gazebo 12 min, 3 jobs). The scripts now also
print each criterion, the number of accepted and refused smoothed paths, and the real rate of the planner loop. The Dockerfile no longer needs the git history.

**Declared before the first run:** the criterion of step 2, unchanged (4 of 5 runs); A = 5 runs with the settings of the replication (Gazebo at 0.3 of real time);
B = 5 runs at real time; all runs reported, none repeated. Three candidates for the cause of the refused paths, which do not replace A: C1, the reference speeds of the release
file (1.2 m/s, 1.2 rad/s); C2, the authors' corridor launch file of December 2023 with its own speeds; C3, the accuracy of OSQP. A, B and C2 had 4 CPUs (load average
below 10 before the start), C1 had 3 (load average 12.7).

| run | time (s) | mean speed (m/s) | mean yaw rate (rad/s) | max speed | max yaw rate | path (m) | min. distance to a wall (m) | body over a wall | time in motion (s) | smoothed paths accepted / refused | planner loop (Hz) | load average | result |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A1 | 48.8 | 0.79 | 0.18 | 1.64 | 1.06 | 38.6 | 0.24 | 0% | 39.8 | 12 / 299 | 9.84 | 6.65 | reached, pass |
| A2 | 45.3 | 0.84 | 0.18 | 1.62 | 1.19 | 37.9 | 0.16 | 0% | 41.4 | 11 / 161 | 9.95 | 6.15 | reached, pass |
| A3 | 74.2 | 0.54 | 0.13 | 1.57 | 1.29 | 40.1 | 0.21 | 0% | 42.3 | 15 / 1625 | 9.87 | 6.42 | reached, fail |
| A4 | 42.1 | 0.92 | 0.19 | 1.64 | 1.12 | 38.6 | 0.14 | 2% | 38.3 | 8 / 158 | 9.91 | 6.69 | reached, pass |
| A5 | 49.2 | 0.78 | 0.18 | 1.49 | 1.20 | 38.4 | 0.18 | 0% | 40.2 | 7 / 437 | 9.94 | 3.34 | reached, pass |
| B1 | 68.6 | 0.60 | 0.14 | 1.76 | 1.46 | 41.5 | 0.13 | 3% | 46.8 | 11 / 559 | 7.94 | 5.14 | reached, fail |
| B2 | 58.3 | 0.71 | 0.19 | 1.80 | 1.22 | 41.2 | 0.17 | 0% | 49.1 | 9 / 225 | 8.52 | 10.92 | reached, fail |
| B3 | 77.9 | 0.56 | 0.15 | 1.61 | 1.47 | 43.5 | 0.07 | 17% | 49.4 | 8 / 487 | 7.19 | 12.86 | reached, fail |
| B4 | 51.3 | 0.80 | 0.18 | 1.85 | 1.11 | 41.2 | 0.21 | 0% | 44.1 | 6 / 160 | 8.55 | 14.60 | reached, fail |
| B5 | 73.7 | 0.58 | 0.16 | 1.58 | 1.36 | 42.6 | 0.21 | 0% | 48.4 | 8 / 434 | 7.46 | 12.67 | reached, fail |
| C1-1 | 45.6 | 0.82 | 0.17 | 1.39 | 1.40 | 37.6 | 0.15 | 0% | 43.7 | 10 / 31 | 10.01 | 3.85 | reached, pass |
| C1-2 | 47.9 | 0.80 | 0.18 | 1.39 | 1.63 | 38.1 | 0.20 | 0% | 47.2 | 9 / 19 | 10.01 | 2.87 | reached, pass |
| C1-3 | 50.1 | 0.76 | 0.17 | 1.39 | 1.79 | 38.1 | 0.19 | 0% | 49.6 | 8 / 19 | 10.01 | 12.18 | reached, pass |
| C1-4 | 41.6 | 0.93 | 0.17 | 1.41 | 0.92 | 38.7 | 0.15 | 1% | 40.9 | 10 / 18 | 10.01 | 2.83 | reached, pass |
| C1-5 | 48.1 | 0.81 | 0.20 | 1.26 | 1.52 | 38.9 | 0.20 | 0% | 47.4 | 9 / 10 | 10.01 | 3.07 | reached, pass |
| C2-1 | 238.5 | 0.13 | 0.05 | 1.57 | 0.98 | 30.6 | 0.44 | 0% | 39.8 | 49 / 3244 | 9.81 | 9.01 | timeout, fail |
| C2-2 | 82.6 | 0.50 | 0.10 | 1.44 | 0.99 | 41.1 | 0.56 | 0% | 60.2 | 36 / 828 | 9.56 | 3.32 | reached, fail |
| D1 | 45.4 | 0.85 | 0.18 | 1.54 | 1.23 | 38.7 | 0.14 | 2% | 38.8 | 10 / 266 | 9.89 | 11.32 | reached, pass |
| D2 | 51.9 | 0.74 | 0.17 | 1.55 | 1.28 | 38.5 | 0.17 | 0% | 41.8 | 10 / 427 | 9.95 | 15.73 | reached, fail |
| D3 | 61.6 | 0.64 | 0.15 | 1.53 | 1.25 | 39.2 | 0.14 | 8% | 40.6 | 12 / 894 | 9.98 | 9.11 | reached, fail |
| D4 | 44.3 | 0.87 | 0.19 | 1.71 | 1.15 | 38.5 | 0.16 | 0% | 39.5 | 9 / 222 | 9.78 | 7.11 | reached, pass |
| D5 | 50.9 | 0.75 | 0.18 | 1.64 | 1.10 | 38.4 | 0.24 | 0% | 42.3 | 7 / 288 | 10.00 | 4.39 | reached, fail |

- **A passes: 4 of 5 runs.** Two of them are close to the limit of 50.1 s. The planner ran at 9.8 to 10.0 Hz (in A1, 5.4% of the loops were late, slightly more than the 5% we had allowed). The five later runs D with the same settings do not pass as an experiment (2 of 5, see the end).
- **B fails: 0 of 5.** The planner did not keep its 10 Hz (7.2 to 8.5 Hz). Other jobs were running at that time (load average up to 14.6). So the travel time depends on the computer.
- **The share of refused paths is the same as in the replication**: 98.1% in A, 97.8% in B, 97.7% there. So the faster computer does not find better paths; it probably only tries again sooner.
- **C1: 5 of 5 runs pass**, median 47.9 s, although the reference speed is lower. 32% of the smoothed paths are accepted, so the robot waits less. The rule for "explains the
  refusals" (at least 50% accepted) is not met. The third run (50.1 s) is just inside the limit. The maximum speed is lower than in the paper (1.26 to 1.41 against 1.68 m/s).
- **C2 fails**: one run stopped in the corridor until the limit of 240 s (simulated), one needed 82.6 s, and only 2% of the smoothed paths were accepted. We stopped C2 after these two
  runs, not five as declared, because its result could no longer change. Its goal (18, 0) is our choice.
- **C3: the cause of the refusals is the acceleration limit, not OSQP and not the collision check.** `OSQPSolveDiv` ends with `isDynamicFeasible`, and the message `OSQP failed` is the
  same for all reasons. In an instrumented copy of the planner (kinematic loop, one run per setting) we computed the peaks of each smoothed path and solved the same QP exactly
  (linear system of the optimality conditions):

  | setting | smoothed paths | over `pa_max` = 2.8 m/s² | median peak acceleration (m/s²) | through an obstacle | accepted, OSQP | accepted, exact solution |
  |---|---|---|---|---|---|---|
  | 1.5 m/s, 1.0 rad/s | 511 | 97% | 4.1 | 24% | 11 | 9 |
  | 1.2 m/s, 1.2 rad/s | 31 | 65% | 3.1 | 10% | 9 | 7 |
  | corridor file, 1.6 m/s, 1.2 rad/s | 397 | 92% | 3.6 | 31% | 23 | 20 |

  The limits for speed and yaw rate were never exceeded, the one for yaw acceleration in under 1% of the paths. OSQP always reported "solved"; its paths are about 1 cm from the exact ones (median).
  In the Gazebo runs A, only 11 of 2680 refused paths came as far as the collision check. A higher `pa_max` was not tested: the paper does not give the value of Table I.
- Two earlier attempts of C3 gave no data (the added output came after an early return; then a library was not rebuilt) and are not counted.
- The erosion in the map node was discarded from the source: it only changes the topic `erode_map`, not `local_map`, which the planner reads.
- **Start and goal** are our choice, from the recording in commit `fb38a63`, which was later removed; we do not know its conditions. The deleted `corridor_swift.launch` of legged_control starts
  the robot at the other end (x = -18), as in C2.
- **Licences of what the build downloads:** legged_control, OCS2 and osqp-eigen BSD-3-Clause; OSQP and ocs2_robotic_assets Apache-2.0; NLopt LGPL-2.1 (as built by default); matplotlib-cpp MIT;
  pinocchio and hpp-fcl have BSD-type licence files; realsense_ros_gazebo names Apache 2.0 in `package.xml` and has no licence file. agile_navigation itself has no licence file. No file of these projects is copied into this branch.

**Test from a fresh clone of the pushed branch** (3 CPUs, load average 4 to 7; the layers without changes came from the build cache):

- Default command (one run, speeds of the paper): **the robot fell** at 17.3 s, that is, the body dropped below 0.15 m, and the demo ended with `FAIL`. It is the only fall in the 32 runs with this
  start and goal on the two computers (tables above and this test), and its trajectory was not saved. We do not know the reason. In a few other runs the body dropped to 0.16 or 0.17 m and the robot recovered.
- `VREF=1.2 WREF=1.2` (one run): goal reached in 48.4 s, 0.79 m/s, max 1.39 m/s, 8 smoothed paths accepted and 19 refused, `PASS`.
- Kinematic demo (one run): goal reached in 98.0 s, `FAIL` as expected.
- D: after the fall we declared five more default runs with saved trajectories (rows D1 to D5; load average 4 to 16). No fall, but **only 2 of 5 pass** (44.3 to 61.6 s; two of the three others miss the limits by less than 2 s).

**All runs with the speeds of the paper and Gazebo at 0.3 of real time:** 8 of 21 pass (first computer 2 of 10; second computer 6 of 11: A, the default run and D). With the
speeds of the release file 6 of 6 pass.
