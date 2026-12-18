#!/bin/bash
# P6 round 2, final evaluation: the final pick F against the defaults D and round 1's trial 75 (R) on the 10 fresh
# test worlds, and F on the seen benchmarks. Protocol: personal_hub notes/apf_tuning_round2_protocol_20261113.md
# ("Final evaluation"); F's gains: notes/apf_tuning_round2_selection_result_20261113.md (scripts/batch_runs/p6r2/
# selection.json). Run once; never used to change the gains. Every stage that starts Gazebo needs the owner's go.
#
# Stages, run on the host:
#   scripts/run_p6r2_final.sh install            build x3_description and x3_nav_bringup in the container so the 10 test
#                                                worlds and their paths are installed (no Gazebo); do it once, and say so
#                                                in the result note
#   scripts/run_p6r2_final.sh test [--dry-run]   fresh test set: world_test_01..10 (path1), 5 repeats, arms D, F, R,
#                                                repeat-major with the arms alternating (150 runs); manifests
#                                                scripts/batch_runs/manifest_p6r2_final_{D,F,R}.csv
#   scripts/run_p6r2_final.sh seen-mg [--dry-run] F on the 7 P14 multi-goal scenarios of world_1..5, 5 repeats (35 runs);
#                                                manifest manifest_p6r2_final_seen_F.csv (D and R: round-1 manifests)
#   scripts/run_p6r2_final.sh seen-g2g [unit ..] F on world_1, 139 goals, units APF_tuned_run1..5 through
#                                                run_p14_g2g.sh into trial_results_p6r2_final/ (D and R: trial_results_p6)
# test, seen-mg and seen-g2g resume: finished jobs and complete units are skipped.
set -u
HOST_WT=$(cd "$(dirname "$0")/.." && pwd)
NAME=$(basename "$HOST_WT")
WT=/X3_ROS2_ws/.claude/worktrees/$NAME
REPS=5
TEST_SC=$(for i in 01 02 03 04 05 06 07 08 09 10; do printf 'world_test_%s/path1 ' "$i"; done)
SEEN_SC="world_1/path1 world_1/path2 world_1/path3 world_2/path1 world_3/path1 world_4/path1 world_5/path1"
STAGE=${1:-}; shift || true

if [ -n "$(git -C "$HOST_WT" status --porcelain -- src scripts/batch_multigoal.py scripts/run_p14_g2g.sh \
           scripts/run_p6r2_final.sh scripts/p6_stage2_candidates.json scripts/batch_runs/p6r2/selection.json \
           ':!src/x3_apf_planner/x3_apf_planner/__pycache__')" ]; then
    echo "uncommitted changes to the code these runs depend on; commit first" >&2; exit 1
fi
gains() {  # "<prefix> k:=v ..." for arm $2: D = nothing (node defaults), F = the final pick, R = round 1's trial 75
    case $2 in
        D) ;;
        F) python3 -c "import json,sys
g=json.load(open(sys.argv[1]))['picked']['gains']
print(' '.join(f'{sys.argv[2]} {k}:={v!r}' for k,v in g.items()))" "$HOST_WT/scripts/batch_runs/p6r2/selection.json" "$1" ;;
        R) python3 -c "import json,sys
c={c['label']:c for c in json.load(open(sys.argv[1]))['candidates']}['t75']
print(' '.join(f'{sys.argv[2]} {k}:={v!r}' for k,v in c['gains'].items()))" "$HOST_WT/scripts/p6_stage2_candidates.json" "$1" ;;
    esac
}
in_container() { docker exec relaxed_shaw bash -c "cd $WT && export GIT_DIR=/X3_ROS2_ws/.git/worktrees/$NAME && $1"; }
need_worlds() {    # checked in the container: the symlink install points to container paths
    case " $* " in *" --dry-run "*) return 0 ;; esac    # a dry run only lists jobs
    for i in 01 05 10; do
        in_container "test -e install/x3_description/share/x3_description/worlds/world_test_$i.sdf" \
            || { echo "test worlds not installed: run '$0 install' first" >&2; exit 1; }
    done
}

case $STAGE in
install)
    in_container "source /opt/ros/humble/setup.bash && source /X3_ROS2_ws/install/setup.bash && \
        colcon build --symlink-install --packages-select x3_description x3_nav_bringup x3_experiment_runner"
    ls "$HOST_WT/install/x3_description/share/x3_description/worlds" | grep -c world_test_ ;;
test)
    need_worlds "$@"
    for rep in $(seq 1 $REPS); do
        for arm in D F R; do
            echo "$(date +%F_%T) test set repeat $rep arm $arm"
            in_container "GZ_HEADLESS=1 python3 scripts/batch_multigoal.py \
                --manifest scripts/batch_runs/manifest_p6r2_final_$arm.csv --scenarios $TEST_SC --only-model APF \
                --apf-reps $rep $(gains --apf-param $arm) $*"
        done
    done ;;
seen-mg)
    for rep in $(seq 1 $REPS); do
        echo "$(date +%F_%T) seen multi-goal repeat $rep arm F"
        in_container "GZ_HEADLESS=1 python3 scripts/batch_multigoal.py \
            --manifest scripts/batch_runs/manifest_p6r2_final_seen_F.csv --scenarios $SEEN_SC --only-model APF \
            --apf-reps $rep $(gains --apf-param F) $*"
    done ;;
seen-g2g)
    units=${*:-$(for i in $(seq 1 $REPS); do printf 'APF_tuned_run%s ' "$i"; done)}
    in_container "OUT_ROOT=$WT/trial_results_p6r2_final APF_TUNED_ARGS='$(gains --planner-param F)' \
        bash scripts/run_p14_g2g.sh '$units'" ;;
*)
    echo "usage: $0 install | test [--dry-run] | seen-mg [--dry-run] | seen-g2g [unit ...]" >&2; exit 1 ;;
esac
echo "$(date +%F_%T) done $STAGE"
