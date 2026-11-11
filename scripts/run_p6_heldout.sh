#!/bin/bash
# P6 held-out confirmation in Gazebo: tuned APF (stage-2 choice) against default APF rerun in the same batches.
# Protocol: personal_hub notes/apf_tuning_protocol_20261110.md ("Held-out confirmation") and
# notes/apf_tuning_heldout_comparison_20261110.md; tuned gains: notes/apf_tuning_stage2_result_20261110.md
# (candidate TUNED below in scripts/p6_stage2_candidates.json). Run once; never used to change the gains.
#
# Stages, run on the host:
#   scripts/run_p6_heldout.sh mg  [--dry-run]   multi-goal: 7 P14 scenarios x 5 repeats per gain set, repeat-major,
#                                               default then tuned in each repeat; manifests
#                                               scripts/batch_runs/manifest_p6_heldout_{default,tuned}.csv
#   scripts/run_p6_heldout.sh g2g [unit ...]    goal-to-goal: world_1, 139 goals, APF_default_run1, APF_tuned_run1,
#                                               ..., run5, through run_p14_g2g.sh into trial_results_p6/
# Both resume: finished jobs and complete units are skipped.
set -u
HOST_WT=$(cd "$(dirname "$0")/.." && pwd)
NAME=$(basename "$HOST_WT")
WT=/X3_ROS2_ws/.claude/worktrees/$NAME
TUNED=t75
REPS=5
SC="world_1/path1 world_1/path2 world_1/path3 world_2/path1 world_3/path1 world_4/path1 world_5/path1"
STAGE=${1:-}; shift || true

if [ -n "$(git -C "$HOST_WT" status --porcelain -- src scripts/batch_multigoal.py scripts/run_p14_g2g.sh \
           scripts/run_p6_heldout.sh scripts/p6_stage2_candidates.json)" ]; then
    echo "uncommitted changes to the code these runs depend on; commit first" >&2; exit 1
fi
gains() {  # "<prefix> k:=v ..." for the tuned candidate
    python3 -c "import json,sys
c={c['label']:c for c in json.load(open(sys.argv[1]))['candidates']}[sys.argv[2]]
print(' '.join(f'{sys.argv[3]} {k}:={v!r}' for k,v in c['gains'].items()))" \
        "$HOST_WT/scripts/p6_stage2_candidates.json" "$TUNED" "$1"
}
in_container() { docker exec relaxed_shaw bash -c "cd $WT && export GIT_DIR=/X3_ROS2_ws/.git/worktrees/$NAME && $1"; }

case $STAGE in
mg)
    for rep in $(seq 1 $REPS); do
        for side in default tuned; do
            [ $side = tuned ] && params=$(gains --apf-param) || params=""
            echo "$(date +%F_%T) multi-goal repeat $rep $side"
            in_container "GZ_HEADLESS=1 python3 scripts/batch_multigoal.py \
                --manifest scripts/batch_runs/manifest_p6_heldout_$side.csv --scenarios $SC --only-model APF \
                --apf-reps $rep $params $*"
        done
    done ;;
g2g)
    units=${*:-$(for i in $(seq 1 $REPS); do printf 'APF_default_run%s APF_tuned_run%s ' "$i" "$i"; done)}
    in_container "OUT_ROOT=$WT/trial_results_p6 APF_TUNED_ARGS='$(gains --planner-param)' \
        bash scripts/run_p14_g2g.sh '$units'" ;;
*)
    echo "usage: $0 mg [--dry-run] | g2g [unit ...]" >&2; exit 1 ;;
esac
echo "$(date +%F_%T) done $STAGE"
