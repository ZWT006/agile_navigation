#!/bin/bash
# Gazebo closed loop: A1, legged_control (tracking branch), map node and planner. The walls exist only in the planner's
# map, as in the README (empty_world); collisions are checked against the map image.
source /legged_ws/devel/setup.bash
source /ws/devel/setup.bash --extend
export ROS_PACKAGE_PATH="/legged_ws/src:/ocs2_ws/src:$ROS_PACKAGE_PATH"
export ROBOT_TYPE=a1
SRC=/ws/src/agile_navigation
RUNS=${RUNS:-1}
OUT_DIR=${OUT_DIR:-$(mktemp -d)}
CTRL=${CTRL:-legged_controller}
mkdir -p "$OUT_DIR"
# Our choice: start and goal of a run that the authors recorded (fast_navigation/datas/realworld_odom.csv of commit fb38a63,
# in the history but not on the current branches); the paper gives none. x y in m, yaw in degrees
read -r -a START <<< "${START:-17.73 0.06 -90}"
read -r -a GOAL <<< "${GOAL:--17.61 0.10 173}"
RATE=$(python3 -c "import sys; print(int(1000 * float(sys.argv[1])))" "${RTF:-0.3}")
sed "s/<real_time_update_rate>1000</<real_time_update_rate>${RATE}</" \
  /legged_ws/src/legged_control/legged_gazebo/worlds/empty_world.world > "$OUT_DIR/empty_rtf.world"
files=()
for i in $(seq 1 "$RUNS"); do
  setsid roslaunch "$SRC/docker/launch/gazebo.launch" world:="$OUT_DIR/empty_rtf.world" controller:="$CTRL" \
    vref:="${VREF:-1.5}" wref:="${WREF:-1.0}" planner:="${PLANNER:-swift_planner.launch}" \
    x:="${START[0]}" y:="${START[1]}" yaw:="$(python3 -c "import math, sys; print(math.radians(float(sys.argv[1])))" "${START[2]}")" > "$OUT_DIR/gz_$i.log" 2>&1 &
  pid=$!
  begin=$(date +%s)
  if timeout 400 python3 "$SRC/docker/start_robot.py" "controllers/$CTRL"; then
    timeout "${WALL_LIMIT:-1700}" python3 "$SRC/docker/monitor.py" --goal "${GOAL[@]}" --fall-height 0.15 \
      --map "$SRC/grid_path_searcher/map/fake_corridor.png" --out "$OUT_DIR/gz_$i"
  fi
  echo "[demo] run $i: $(($(date +%s) - begin)) s of wall time, load average $(cut -d' ' -f1-3 /proc/loadavg)"
  cp "$SRC"/fast_navigation/datas/targetworld_odom.csv "$OUT_DIR/gz_${i}_target.csv" 2>/dev/null
  kill -INT -- -"$pid" 2>/dev/null
  for _ in $(seq 20); do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
  kill -KILL -- -"$pid" 2>/dev/null; wait "$pid" 2>/dev/null
  [ -f "$OUT_DIR/gz_$i.json" ] && files+=("$OUT_DIR/gz_$i.json")
done
python3 "$SRC/docker/summary.py" 0.66 "${files[@]}"
