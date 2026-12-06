#!/bin/bash
# Headless IPC demo (OSRR replication).
#  1) Paper Sec. IV-A benchmark: avoid a suddenly appearing object (ideal drone model, fast_avoid test node),
#     swept over reference speeds (VREFS, via fsm/ref_dis) and triggering distances d_t (TRIGGER_DISTS).
#  2) Forest navigation: rc_forest.pcd map, CPU LiDAR simulator, SO(3) quadrotor dynamics, goal(s) FOREST_GOALS.
# Prints per-run lines and a final "[demo] RESULT: PASS|FAIL".
set -u
source /ws/devel/setup.bash
DOMAIN=${ROS_DOMAIN_ID:-311}
export ROS_MASTER_URI=http://localhost:$((11300 + DOMAIN))
export ROS_HOME=/tmp/roshome; mkdir -p $ROS_HOME
export ROSCONSOLE_STDOUT_LINE_BUFFERED=1
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-3}
OUT=${OUT_DIR:-/out}; mkdir -p "$OUT"; export OUT_DIR=$OUT
DEMO=${DEMO:-all}
TRIGGER_DISTS=${TRIGGER_DISTS:-"3.0 2.0 1.0"}
VREFS=${VREFS:-"2 4 6 8 10"}
PVAJ_TOPIC=${PVAJ_TOPIC:-/pvaj}
FOREST_GOALS=${FOREST_GOALS:-"40,0,1"}
TIMECSV=$(rospack find ipc)/config/time_consuming.csv

roscore -p $((11300 + DOMAIN)) > $ROS_HOME/roscore.log 2>&1 &
CORE=$!
sleep 4
echo "[demo] uptime: $(uptime)"
fail=0

if [ "$DEMO" = all ] || [ "$DEMO" = avoid ]; then
  n=0; ok=0
  for vref in $VREFS; do
  for dt in $TRIGGER_DISTS; do
    log=$OUT/avoid_dt${dt}_v${vref}.log
    timeout -s INT 40 roslaunch ipc_demo avoid.launch obs_dis:=$dt v_ref:=$vref pvaj_topic:=$PVAJ_TOPIC > $log 2>&1 &
    L=$!
    for i in $(seq 1 38); do sleep 1; grep -q "minimum distance" $log && break; done
    sleep 1; kill -INT $L 2>/dev/null; wait $L 2>/dev/null
    vf=$(grep -o "velocity now: [-0-9.e]*" $log | head -1 | awk '{print $3}')
    md=$(grep -o "minimum distance: [-0-9.e]*" $log | head -1 | awk '{print $3}')
    fails=$(grep -c "\[MPC\]: Error" $log)
    n=$((n+1))
    if [ -n "$md" ] && awk "BEGIN{exit !($md > 0)}"; then res=success; ok=$((ok+1)); else res=FAIL; fi
    echo "[avoid] v_ref=${vref} d_t=${dt} m  v_f=${vf:-?} m/s  d_min(minus r=0.25)=${md:-none} m  mpc_errors=${fails}  -> ${res}"
    cp $TIMECSV $OUT/time_avoid_dt${dt}_v${vref}.csv 2>/dev/null
    python3 $(rospack find ipc_demo)/scripts/time_stats.py $TIMECSV "avoid d_t=$dt"
  done; done
  echo "[avoid] success ${ok}/${n}"
  [ $ok -gt 0 ] || fail=1
fi

if [ "$DEMO" = all ] || [ "$DEMO" = forest ]; then
  log=$OUT/forest.log
  timeout -s INT 400 roslaunch ipc_demo forest.launch goals:="$FOREST_GOALS" > $log 2>&1
  grep "\[forest\]" $log | grep -v "map loaded"
  cp $TIMECSV $OUT/time_forest.csv 2>/dev/null
  python3 $(rospack find ipc_demo)/scripts/time_stats.py $TIMECSV "forest"
  echo "[forest] MPC errors: $(grep -c '\[MPC\]: Error' $log), 'UAV is out sfc' events: $(grep -c 'out sfc' $log)"
  grep -q "\[forest\] RESULT: PASS" $log || fail=1
fi

kill -INT $CORE 2>/dev/null; wait $CORE 2>/dev/null
echo "[demo] uptime: $(uptime)"
if [ $fail = 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
