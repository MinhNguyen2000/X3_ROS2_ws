#!/bin/bash
# P14: Gazebo goal-to-goal batches (trial_orchestrator, world_1, 139 goals) for the A1 policies and the same-code
# controls (protocol: personal_hub notes/a1_g2g_protocol_20261106.md). One batch per unit: a fresh headless
# Gazebo, one trial_orchestrator run, teardown. Resumable: a unit whose folder already holds a valid CSV (139
# trials, no frozen-robot run, see complete()) is skipped; any other folder is moved to trial_results_p14/aborted/
# (never deleted) and rerun. A watchdog kills a batch that adds no trial for 20 minutes.
# Runs inside the dev container; on the host: docker exec relaxed_shaw bash <worktree>/scripts/run_p14_g2g.sh [stage]
# Stages: a1_final, apf, a1_best, paper, all (in that order), or a single unit name (e.g. TD3_01101_1500, APF_run3).
# Stage a2 (not part of "all"; protocol: personal_hub notes/a2_g2g_protocol_20261113.md): A2 direct Final
# (TD3_012xx_1500), asymmetric delta Final (TD3_014xx_1500) and a fresh APF rerun (APF_a2_run1..5), interleaved;
# TD3_01401_1500 first as the smoke test.
# Stage sac (not part of "all"; protocol: personal_hub notes/sac_g2g_protocol_20261222.md): SAC direct Final
# (SAC_015xx_1500), SAC asymmetric delta Final (SAC_016xx_1500) and a fresh APF rerun (APF_sac_run1..5),
# interleaved; SAC_01601_1500 first as the smoke test.
WT=$(cd "$(dirname "$0")/.." && pwd)
OUT_ROOT=$WT/trial_results_p14
N_GOALS=139
STAGE=${1:-all}
source /opt/ros/humble/setup.bash && source "$WT/install/setup.bash"   # ROS setup files fail under set -u
set -u
export ROS_DOMAIN_ID=66 ROS_LOCALHOST_ONLY=0 LIDAR_TYPE=x3 GZ_HEADLESS=1
unset ROS_DISCOVERY_SERVER   # the devcontainer points it at the server the robot uses (tasks.md P2, 2026-11-13)
export IGN_GAZEBO_RESOURCE_PATH=$WT/install/x3_description/share:${IGN_GAZEBO_RESOURCE_PATH:-}

A1_FINAL="TD3_01101_1500 TD3_01102_1500 TD3_01103_1500"
APF="APF_run1 APF_run2 APF_run3 APF_run4 APF_run5"
A1_BEST="TD3_01101_1300 TD3_01103_1400"      # TD3_01102_1500 is both Final and Best
PAPER=$(for i in $(seq 396 405); do printf 'TD3_00%s_1000 ' "$i"; done)
A2="TD3_01401_1500 APF_a2_run1 TD3_01201_1500 TD3_01202_1500 TD3_01402_1500 APF_a2_run2 TD3_01203_1500 TD3_01403_1500
 TD3_01204_1500 TD3_01404_1500 APF_a2_run3 TD3_01205_1500 TD3_01405_1500 TD3_01206_1500 TD3_01406_1500 APF_a2_run4
 TD3_01207_1500 TD3_01407_1500 TD3_01208_1500 TD3_01408_1500 APF_a2_run5 TD3_01209_1500 TD3_01409_1500 TD3_01210_1500
 TD3_01410_1500"
SAC="SAC_01601_1500 APF_sac_run1 SAC_01501_1500 SAC_01502_1500 SAC_01602_1500 APF_sac_run2 SAC_01503_1500 SAC_01603_1500
 SAC_01504_1500 SAC_01604_1500 APF_sac_run3 SAC_01505_1500 SAC_01605_1500 SAC_01506_1500 SAC_01606_1500 APF_sac_run4
 SAC_01507_1500 SAC_01607_1500 SAC_01508_1500 SAC_01608_1500 APF_sac_run5 SAC_01509_1500 SAC_01609_1500 SAC_01510_1500
 SAC_01610_1500"
case $STAGE in
    a1_final) UNITS=$A1_FINAL ;; apf) UNITS=$APF ;; a1_best) UNITS=$A1_BEST ;; paper) UNITS=$PAPER ;; a2) UNITS=$A2 ;; sac) UNITS=$SAC ;;
    all) UNITS="$A1_FINAL $APF $A1_BEST $PAPER" ;; *) UNITS=$STAGE ;;
esac

complete() {  # a CSV in $1 with N_GOALS trials and no frozen-robot run (>= 5 consecutive failed trials with 0 m travelled)
    python3 - "$1" "$N_GOALS" <<'PY'
import csv, glob, sys
for f in sorted(glob.glob(sys.argv[1] + '/world_1_*.csv')):
    rows = list(csv.DictReader(open(f)))
    if len(rows) != int(sys.argv[2]):
        continue
    run = 0
    for r in rows:
        run = run + 1 if (r['success'] != 'True' and float(r['distance_traveled_odom']) < 0.05) else 0
        if run >= 5:
            break
    if run < 5:
        sys.exit(0)
sys.exit(1)
PY
}

frozen() {  # true when the (possibly partial) CSV in $1 already holds >= 5 consecutive failed trials with 0 m travelled
    python3 - "$1" <<'PY'
import csv, glob, sys
run = 0
for f in sorted(glob.glob(sys.argv[1] + '/world_1_*.csv')):
    for r in csv.DictReader(open(f)):
        run = run + 1 if (r['success'] != 'True' and float(r['distance_traveled_odom']) < 0.05) else 0
        if run >= 5:
            sys.exit(0)
sys.exit(1)
PY
}

teardown() {
    [ -n "${GZ_PID:-}" ] && kill -INT -- "-$GZ_PID" 2>/dev/null
    sleep 5
    pkill -f '[t]rial_orchestrator'; pkill -f '[p]olicy_node'; pkill -f '[a]pf_node'
    pkill -f '[r]f2o_laser_odometry'; pkill -f '[e]kf_node'; pkill -f '[c]ovariance_filter'
    pkill -f '[g]z sim'; pkill -f '[i]gn gazebo'; sleep 3
    pkill -9 -f '[g]z sim'; pkill -9 -f '[i]gn gazebo'; sleep 1
    GZ_PID=
}

source "$WT/scripts/gazebo_lock.sh"; gz_lock_acquire "run_p14_g2g.sh $STAGE" || exit 75   # one Gazebo batch at a time
mkdir -p "$OUT_ROOT/aborted"
for unit in $UNITS; do
  out=$OUT_ROOT/$unit
  if complete "$out"; then echo "$(date +%F_%T) $unit already complete, skipped"; continue; fi
  for attempt in 1 2; do
    if [ -d "$out" ]; then mv "$out" "$OUT_ROOT/aborted/${unit}_$(date +%Y%m%d_%H%M%S)"; fi
    mkdir -p "$out"
    case $unit in
        APF_*) args="--planner APF" ;;
        TD3_011*) args="--planner DRL --model $unit --planner-param control_rate:=10.0" ;;
        SAC_015*) args="--planner DRL --model $unit --planner-param control_rate:=10.0 --planner-param action_mode:=direct" ;;
        TD3_012*) args="--planner DRL --model $unit --planner-param control_rate:=10.0 --planner-param action_mode:=direct" ;;
        TD3_014*|SAC_016*) args="--planner DRL --model $unit"
                  for x in control_rate:=10.0 action_mode:=delta delta_act_linear:=0.1 delta_act_angular:=0.1 \
                           delta_act_scale_linear:=1.0 delta_act_scale_angular:=1.0 delta_down:=0.2; do
                      args+=" --planner-param $x"; done ;;
        TD3_*) args="--planner DRL --model $unit" ;;
    esac
    teardown
    echo "$(date +%F_%T) $unit start ($args)"
    setsid ros2 launch x3_description gazebo.launch.py world:=world_1.sdf launch_ekf_odom:=false \
        > "$out/gazebo.log" 2>&1 &
    GZ_PID=$!
    sleep 60
    # shellcheck disable=SC2086
    timeout 4h ros2 run x3_experiment_runner trial_orchestrator --world_name world_1 --output_dir "$out" $args \
        > "$out/orchestrator.log" 2>&1 &
    ORCH=$!
    # watchdog: a hung orchestrator (seen 2026-11-07) stops adding rows; kill it after 20 minutes without progress
    last=-1; stale=0
    while kill -0 "$ORCH" 2>/dev/null; do
        sleep 60
        n=$(cat "$out"/world_1_*.csv 2>/dev/null | wc -l)
        if [ "$n" -eq "$last" ]; then stale=$((stale + 1)); else stale=0; last=$n; fi
        if frozen "$out"; then echo "$(date +%F_%T) $unit frozen robot (5 trials with no motion), killing"; stale=20; fi
        if [ "$stale" -ge 20 ]; then echo "$(date +%F_%T) $unit no new trial for 20 min, killing"; pkill -INT -f '[t]rial_orchestrator'; sleep 10; pkill -9 -f '[t]rial_orchestrator'; fi
    done
    wait "$ORCH"; rc=$?
    teardown
    if complete "$out"; then
        f=$(ls "$out"/world_1_*.csv | head -1)
        echo "$(date +%F_%T) $unit ok rc=$rc success=$(awk -F, 'NR>1 && $8=="True"' "$f" | wc -l)/$N_GOALS"
        break
    else
        echo "$(date +%F_%T) $unit INCOMPLETE rc=$rc attempt $attempt of 2 (a third try is a rerun of this command)"
    fi
  done
done
echo "$(date +%F_%T) done $STAGE"
