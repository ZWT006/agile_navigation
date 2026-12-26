#!/bin/bash
# Kinematic closed loop: authors' map node, planner and fake_robot (a perfect tracker, no physics).
source /ws/devel/setup.bash
SRC=/ws/src/agile_navigation
RUNS=${RUNS:-1}
clock=
OUT_DIR=${OUT_DIR:-$(mktemp -d)}
mkdir -p "$OUT_DIR"
# start and goal as in run_gazebo.sh (x y in m, yaw in degrees)
read -r -a START <<< "${START:-17.73 0.06 -90}"
read -r -a GOAL <<< "${GOAL:--17.61 0.10 173}"
roscore > "$OUT_DIR/roscore.log" 2>&1 &
core=$!
until rostopic list > /dev/null 2>&1; do sleep 0.5; done
# simulated time runs slower than real time, so that a loaded CPU keeps the 10 Hz loop of the planner
SIM_RATE=${SIM_RATE:-0.3}
if [ "$SIM_RATE" != 1 ]; then
  rosparam set /use_sim_time true
  python3 "$SRC/docker/slow_clock.py" "$SIM_RATE" &
  clock=$!
fi
files=()
for i in $(seq 1 "$RUNS"); do
  rosparam set /robot_placed false
  rosrun fast_navigation fake_robot /odometry:=/ground_truth/state /nav_seq_vis:=/nav_seq_vis_checked > /dev/null 2>&1 &
  robot=$!
  python3 "$SRC/docker/place_robot.py" "${START[@]}" &
  place=$!
  until [ "$(rosparam get /robot_placed)" = true ]; do sleep 0.3; done
  setsid roslaunch "$SRC/docker/launch/corridor.launch" vref:="${VREF:-1.5}" wref:="${WREF:-1.0}" \
    planner:="${PLANNER:-swift_planner.launch}" > "$OUT_DIR/kin_$i.log" 2>&1 &
  pid=$!
  timeout "${WALL_LIMIT:-1500}" python3 "$SRC/docker/monitor.py" --goal "${GOAL[@]}" --map "$SRC/grid_path_searcher/map/fake_corridor.png" --out "$OUT_DIR/kin_$i"
  cp "$SRC"/fast_navigation/datas/targetworld_odom.csv "$OUT_DIR/kin_${i}_target.csv" 2>/dev/null
  kill -0 "$robot" 2>/dev/null || echo "[demo] run $i: fake_robot is no longer running"
  kill -INT -- -"$pid" 2>/dev/null; wait "$pid" 2>/dev/null
  kill "$robot" "$place" 2>/dev/null; wait "$robot" "$place" 2>/dev/null
  [ -f "$OUT_DIR/kin_$i.json" ] && files+=("$OUT_DIR/kin_$i.json")
done
[ -n "$clock" ] && kill "$clock"
kill -INT "$core"; wait "$core" 2>/dev/null
python3 "$SRC/docker/summary.py" 0.8 "${files[@]}"
