#!/usr/bin/env bash
# Headless check of the ROS 1 version. OUT_DIR, REPETITIONS, QUERIES: see run_demo.sh.
set -eo pipefail
cd /ws
source devel/setup.bash
out="${OUT_DIR:-$(mktemp -d)}"
export ROS_LOG_DIR="$out/ros"
roscore > "$out/roscore.log" 2>&1 &
core_pid=$!
trap 'kill "$core_pid" 2> /dev/null || true; wait "$core_pid" 2> /dev/null || true' EXIT
until rosparam list > /dev/null 2>&1; do sleep 0.5; done

python3 docker/prepare_map.py arxiv/src/figures/new_exp/simu.png "$out"
status=0
build_bench/bench_ros1 "$out/rvrl.pgm" testmap.pgm "$out" "${REPETITIONS:-5}" "${QUERIES:-50}" \
  | grep -v '^Time for transforming' || status=1
python3 docker/check_figures.py "$out/ros1_paths.csv" arxiv/src/figures/ros_exp_with_goal "$out" || status=1
if [[ "$status" == 0 ]]; then
  echo "[demo] RESULT: PASS"
else
  echo "[demo] RESULT: FAIL"
fi
exit "$status"
