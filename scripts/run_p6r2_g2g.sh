#!/bin/bash
# P6 round 2: one goal-to-goal unit (a fresh headless Gazebo, one trial_orchestrator run, teardown) on a tuning
# world, with the planner arguments given on the command line. Protocol: personal_hub
# notes/apf_tuning_round2_protocol_20261113.md. Used by scripts/tune_apf_gazebo.py; modelled on run_p14_g2g.sh.
#
# Usage, inside the dev container (relaxed_shaw), from any directory:
#   scripts/run_p6r2_g2g.sh <out_dir> <world> <n_goals> [trial_orchestrator args, e.g. --planner APF --planner-param k_att:=12.0 ...]
# Environment: ROS_DOMAIN_ID (default 66) and IGN_PARTITION (default p6r2_<domain>) isolate parallel instances;
#   STOP_ON_COLLISION=1 kills the orchestrator at the first "Obstacle hit" row (the tuning trial is infeasible then).
# Exit status: 0 complete (n_goals rows), 3 stopped on a collision, 2 incomplete after 2 attempts.
# A non-empty <out_dir> is moved to <out_dir>_aborted_<time> first (never deleted).
WT=$(cd "$(dirname "$0")/.." && pwd)
OUT=${1:?out_dir}; WORLD=${2:?world}; N_GOALS=${3:?n_goals}; shift 3
source /opt/ros/humble/setup.bash && source "$WT/install/setup.bash"   # ROS setup files fail under set -u
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-66} ROS_LOCALHOST_ONLY=0 LIDAR_TYPE=x3 GZ_HEADLESS=1
export IGN_PARTITION=${IGN_PARTITION:-p6r2_$ROS_DOMAIN_ID}
export IGN_GAZEBO_RESOURCE_PATH=$WT/install/x3_description/share:${IGN_GAZEBO_RESOURCE_PATH:-}
STOP_ON_COLLISION=${STOP_ON_COLLISION:-0}

csv_rows() { cat "$OUT"/"${WORLD}"_*.csv 2>/dev/null | tail -n +2 | grep -c . ; }

frozen() {  # >= 5 consecutive failed trials with 0 m travelled
    python3 - "$OUT" "$WORLD" <<'PY'
import csv, glob, sys
run = 0
for f in sorted(glob.glob(f'{sys.argv[1]}/{sys.argv[2]}_*.csv')):
    for r in csv.DictReader(open(f)):
        run = run + 1 if (r['success'] != 'True' and float(r['distance_traveled_odom']) < 0.05) else 0
        if run >= 5:
            sys.exit(0)
sys.exit(1)
PY
}

collided() { grep -qs 'Obstacle hit' "$OUT"/"${WORLD}"_*.csv; }

teardown() {
    [ -n "${GZ_PID:-}" ] && kill -INT -- "-$GZ_PID" 2>/dev/null
    sleep 5
    pkill -f "[t]rial_orchestrator.*$OUT"
    # the Gazebo processes of this instance only: they carry this instance's IGN_PARTITION in their environment
    for pid in $(pgrep -f '[i]gn gazebo|[g]z sim|[r]f2o_laser_odometry|[e]kf_node|[c]ovariance_filter|[a]pf_node|[d]wa_node'); do
        tr '\0' '\n' < /proc/$pid/environ 2>/dev/null | grep -qx "IGN_PARTITION=$IGN_PARTITION" && kill -INT "$pid"
    done
    sleep 3
    for pid in $(pgrep -f '[i]gn gazebo|[g]z sim'); do
        tr '\0' '\n' < /proc/$pid/environ 2>/dev/null | grep -qx "IGN_PARTITION=$IGN_PARTITION" && kill -9 "$pid"
    done
    sleep 1
    GZ_PID=
}

if [ -d "$OUT" ] && [ -n "$(ls -A "$OUT" 2>/dev/null)" ]; then mv "$OUT" "${OUT}_aborted_$(date +%Y%m%d_%H%M%S)"; fi
for attempt in 1 2; do
    [ -d "$OUT" ] && mv "$OUT" "${OUT}_aborted_$(date +%Y%m%d_%H%M%S)"
    mkdir -p "$OUT"
    teardown
    echo "$(date +%F_%T) $WORLD start attempt $attempt ($*)"
    setsid ros2 launch x3_description gazebo.launch.py world:="$WORLD".sdf launch_ekf_odom:=false \
        > "$OUT/gazebo.log" 2>&1 &
    GZ_PID=$!
    sleep 60
    timeout 1h ros2 run x3_experiment_runner trial_orchestrator --world_name "$WORLD" --output_dir "$OUT" "$@" \
        > "$OUT/orchestrator.log" 2>&1 &
    ORCH=$!
    last=-1; stale=0; stopped=0
    while kill -0 "$ORCH" 2>/dev/null; do
        sleep 15
        n=$(csv_rows)
        if [ "$n" -eq "$last" ]; then stale=$((stale + 1)); else stale=0; last=$n; fi
        if frozen; then echo "$(date +%F_%T) $WORLD frozen robot, killing"; stale=80; fi
        if [ "$STOP_ON_COLLISION" = 1 ] && collided; then stopped=1; stale=80; fi
        if [ "$stale" -ge 80 ]; then   # 20 min without a new trial
            pkill -INT -f "[t]rial_orchestrator.*$OUT"; sleep 10; pkill -9 -f "[t]rial_orchestrator.*$OUT"
        fi
    done
    wait "$ORCH"; rc=$?
    teardown
    if [ "$stopped" = 1 ]; then echo "$(date +%F_%T) $WORLD stopped on a collision after $(csv_rows) trials"; exit 3; fi
    if [ "$(csv_rows)" -eq "$N_GOALS" ] && ! frozen; then echo "$(date +%F_%T) $WORLD ok rc=$rc"; exit 0; fi
    echo "$(date +%F_%T) $WORLD INCOMPLETE rc=$rc attempt $attempt of 2 ($(csv_rows) of $N_GOALS trials)"
done
exit 2
