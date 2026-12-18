#!/bin/bash
# Headless closed-loop demo of pfcbf_node: start the node, run the simulator, report.
set -eo pipefail
source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
source /ros2_ws/install/setup.bash

OUT="${DEMO_OUT:-$(mktemp -d -t pfcbf_demo.XXXXXX)}"
mkdir -p "$OUT"
export DEMO_OUT="$OUT"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "[demo] output dir: $OUT"
echo "[demo] starting pfcbf_node (log: $OUT/pfcbf_node.log)"
# start the binary directly (not via "ros2 run") so SIGTERM reaches rclcpp
"$(ros2 pkg prefix pfcbf)/lib/pfcbf/pfcbf_node" > "$OUT/pfcbf_node.log" 2>&1 &
NODE_PID=$!

status=0
python3 "$HERE/pfcbf_demo_sim.py" || status=$?

kill -TERM "$NODE_PID" 2>/dev/null || true
wait "$NODE_PID" 2>/dev/null || true

echo "[demo] pfcbf_node: $(grep -c 'Found Solution' "$OUT/pfcbf_node.log" || true) QP solves logged"
grep -m1 -E 'Inititalized Solver|Error when initializing' "$OUT/pfcbf_node.log" | sed 's/^/[demo] pfcbf_node: /' || true
exit "$status"
