#!/bin/bash
# P6 stage 2: the APF candidates of scripts/p6_stage2_candidates.json (defaults + 5 stage-1 gain sets) on the three
# tuning worlds, 3 repeats each, one manifest per candidate (scripts/batch_runs/manifest_p6s2_<label>.csv).
# Protocol: personal_hub notes/apf_tuning_protocol_20261110.md (stage 2) and apf_tuning_protocol_v2_20261110.md.
#
# Runs inside the dev container relaxed_shaw, repeat-major (repeat 1 of every candidate, then repeat 2, then 3), so
# slow drift over the session affects every candidate alike. Resumable: batch_multigoal.py skips jobs already ok
# in a manifest, so rerunning the script continues where it stopped.
#
# Usage on the host: scripts/run_p6_stage2.sh [--dry-run] [extra batch_multigoal.py args]
# Score afterwards:  python3 scripts/metrics/p6_stage2.py
set -u
HOST_WT=$(cd "$(dirname "$0")/.." && pwd)
NAME=$(basename "$HOST_WT")
WT=/X3_ROS2_ws/.claude/worktrees/$NAME
REPS=3
SC="world_tune_clutter/path1 world_tune_trap/path1 world_tune_gap/path1"

# code_state records HEAD only, so refuse to run with uncommitted changes to the code the runs depend on
if [ -n "$(git -C "$HOST_WT" status --porcelain -- src scripts/batch_multigoal.py scripts/p6_stage2_candidates.json)" ]; then
    echo "uncommitted changes under src/ or in the runner or candidates file; commit first" >&2
    git -C "$HOST_WT" status --short -- src scripts/batch_multigoal.py scripts/p6_stage2_candidates.json >&2
    exit 1
fi

labels() { python3 -c "import json,sys; print(' '.join(c['label'] for c in json.load(open(sys.argv[1]))['candidates']))" \
           "$HOST_WT/scripts/p6_stage2_candidates.json"; }
params() { python3 -c "import json,sys
c={c['label']:c for c in json.load(open(sys.argv[1]))['candidates']}[sys.argv[2]]
print(' '.join(f'--apf-param {k}:={v!r}' for k,v in c['gains'].items()))" "$HOST_WT/scripts/p6_stage2_candidates.json" "$1"; }

for rep in $(seq 1 $REPS); do
    for label in $(labels); do
        echo "$(date +%F_%T) repeat $rep candidate $label"
        docker exec relaxed_shaw bash -c "cd $WT && export GIT_DIR=/X3_ROS2_ws/.git/worktrees/$NAME && \
            GZ_HEADLESS=1 python3 scripts/batch_multigoal.py --manifest scripts/batch_runs/manifest_p6s2_$label.csv \
            --scenarios $SC --only-model APF --apf-reps $rep $(params "$label") $*"
    done
done
echo "$(date +%F_%T) done"
