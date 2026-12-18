#!/bin/bash
# P16, final DWA evaluation on the 10 fresh test worlds: the tuned set F against the defaults D, 5 repeats each on
# world_test_01..10 (path1), repeat-major with the arms alternating (100 runs). Protocol: personal_hub
# projects/drl_action_space_nav/notes/dwa_tuning_protocol_amendment_20261216.md. Analysis: scripts/metrics/p16dwa_final.py.
# Run once, after the selection is recorded and committed; never used to change the parameters. A real run needs the
# owner's go and no other Gazebo (batch_multigoal.py kills every Gazebo it finds between jobs).
#
#   scripts/run_p16dwa_final.sh test --dry-run   list the jobs; starts nothing (P16_SELECTION=<file> to try another pick)
#   scripts/run_p16dwa_final.sh test             run them; finished jobs are skipped, so it resumes
set -u
HOST_WT=$(cd "$(dirname "$0")/.." && pwd)
NAME=$(basename "$HOST_WT")
WT=/X3_ROS2_ws/.claude/worktrees/$NAME
REPS=5
TEST_SC=$(for i in 01 02 03 04 05 06 07 08 09 10; do printf 'world_test_%s/path1 ' "$i"; done)
SELECTION=${P16_SELECTION:-$HOST_WT/scripts/batch_runs/p16dwa/selection.json}
STAGE=${1:-}; shift || true
[ "$STAGE" = test ] || { echo "usage: $0 test [--dry-run]" >&2; exit 1; }
DRY=; case " $* " in *" --dry-run "*) DRY=1 ;; esac

[ -f "$SELECTION" ] || { echo "no selection at $SELECTION: run the search and 'tune_dwa_gazebo.py select' first" >&2; exit 1; }
F_ARGS=$(python3 -c "import json,sys
p=json.load(open(sys.argv[1]))['picked']
if not p: sys.exit('no set beat the defaults, so there is no comparison to run')
print(' '.join(f'--classical-param DWA:{k}:={v!r}' for k,v in p['gains'].items()))" "$SELECTION") || exit 1

in_container() { docker exec relaxed_shaw bash -c "cd $WT && export GIT_DIR=/X3_ROS2_ws/.git/worktrees/$NAME && $1"; }

if [ -z "$DRY" ]; then
    git -C "$HOST_WT" ls-files --error-unmatch -- "$SELECTION" >/dev/null 2>&1 \
        || { echo "commit $SELECTION first: the pick is recorded before any evaluation run" >&2; exit 1; }
    if [ -n "$(git -C "$HOST_WT" status --porcelain -- src scripts/batch_multigoal.py scripts/run_p16dwa_final.sh \
               "$SELECTION" ':!src/x3_apf_planner/x3_apf_planner/__pycache__')" ]; then
        echo "uncommitted changes to the code these runs depend on; commit first" >&2; exit 1
    fi
    # both checked in the container, where the symlink install resolves
    in_container "for i in 01 02 03 04 05 06 07 08 09 10; do \
        test -e install/x3_description/share/x3_description/worlds/world_test_\$i.sdf || exit 1; done" \
        || { echo "test worlds not installed in $NAME: build x3_description and x3_nav_bringup there" >&2; exit 1; }
    in_container "source install/setup.bash && ros2 pkg prefix rf2o_laser_odometry >/dev/null" \
        || { echo "rf2o not found: build $NAME with /X3_ROS2_ws/install/setup.bash sourced first" >&2; exit 1; }
fi

for rep in $(seq 1 $REPS); do
    for arm in D F; do
        params=; [ "$arm" = F ] && params=$F_ARGS
        echo "$(date +%F_%T) test set repeat $rep arm $arm"
        in_container "GZ_HEADLESS=1 python3 scripts/batch_multigoal.py \
            --manifest scripts/batch_runs/manifest_p16dwa_final_$arm.csv --scenarios $TEST_SC \
            --classical DWA --only-model DWA --classical-reps $rep $params $*" || exit 1
    done
done
echo "$(date +%F_%T) done $STAGE"
