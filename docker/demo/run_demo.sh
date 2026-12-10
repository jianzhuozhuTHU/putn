#!/bin/bash
# Headless PUTN closed-loop demo. Prints "[demo] RESULT: PASS|FAIL".
source /putn_ws/devel/setup.bash
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11359}
PORT=$(echo "$ROS_MASTER_URI" | sed -E 's#.*:([0-9]+).*#\1#')
export ROS_HOME=/tmp/roshome; mkdir -p $ROS_HOME
SCENE=${SCENE:-map1}
echo "[demo] scene=$SCENE master=$ROS_MASTER_URI"
roslaunch -p "$PORT" /putn_ws/src/putn/docker/launch/demo.launch scene:=$SCENE > /tmp/roslaunch.log 2>&1 &
LPID=$!
python -u /putn_ws/src/putn/docker/demo/run_demo.py
RC=$?
kill -INT $LPID 2>/dev/null; sleep 5; kill -9 $LPID 2>/dev/null; pkill -9 gzserver 2>/dev/null
echo "[demo] --- global_planning_node (PF-RRT*) message counts ---"
grep -aoE "Get a [a-z ]+path|No solution found|achieved the goal|state of [a-z ]+planning|start point can.t be projected" /tmp/roslaunch.log | sort | uniq -c
grep -aoE "Current size of tree: [0-9]+" /tmp/roslaunch.log | tail -n 1
# copy full logs if an output dir is mounted (-v /some/dir:/out)
[ -d /out ] && cp /tmp/roslaunch.log /tmp/controller.log /out/ 2>/dev/null
exit $RC
