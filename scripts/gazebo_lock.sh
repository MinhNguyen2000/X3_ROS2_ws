#!/bin/bash
# Source me (inside the dev container). One Gazebo batch at a time: the batch scripts kill every Gazebo and
# planner process in the container when they start and stop (pkill in teardown, in batch_multigoal.py), so a second
# batch silently kills the first (2026-12-22, A2 goal-to-goal rerun vs the SAC batch).
#   gz_lock_acquire <label>   refuse (return 1) when another batch holds the lock, or when Gazebo/batch processes
#                             are already running that are not ours (covers batches started before the lock existed)
#   GZ_LOCK_FORCE=1           take it anyway (deliberate takeover only)
# The lock is released when the sourcing shell exits. A lock whose owner pid is gone is stale and taken over.
# Overrides for tests: GZ_LOCK (lock directory), GZ_PROC_RE (process pattern).
GZ_LOCK=${GZ_LOCK:-/tmp/gazebo_busy.lock}
GZ_PROC_RE=${GZ_PROC_RE:-'[i]gn gazebo|[g]z sim|[g]azebo[.]launch|[t]rial_orchestrator|[b]atch_multigoal[.]py|[g]oal_sequence_(server|client)'}

gz_other_procs() {  # matching processes that are not this shell, its ancestors or its descendants
    ps -eo pid=,ppid=,args= | awk -v me=$$ -v re="$GZ_PROC_RE" '
        { ppid[$1] = $2; line[$1] = $0 }
        END { for (p = me; p > 1; p = ppid[p]) skip[p] = 1
              for (p in line) for (q = p; q > 1; q = ppid[q]) if (q == me) { skip[p] = 1; break }   # our own subshells
              for (p in line) if (!(p in skip) && line[p] ~ re) print line[p] }'
}

gz_lock_release() {
    [ -f "$GZ_LOCK/owner" ] && grep -q "^pid=$$ " "$GZ_LOCK/owner" && rm -rf "$GZ_LOCK"
}

gz_lock_acquire() {
    local label=${1:-unnamed} holder procs
    if [ -d "$GZ_LOCK" ]; then
        holder=$(cat "$GZ_LOCK/owner" 2>/dev/null)
        local hpid; hpid=$(sed -n 's/^pid=\([0-9]*\) .*/\1/p' <<<"$holder")
        if [ -n "$hpid" ] && kill -0 "$hpid" 2>/dev/null && [ "${GZ_LOCK_FORCE:-0}" != 1 ]; then
            echo "$(date +%F_%T) REFUSED: Gazebo is in use. Lock held by: $holder" >&2
            echo "  Wait for it to finish, or set GZ_LOCK_FORCE=1 to take over (this kills its Gazebo)." >&2
            return 1
        fi
        rm -rf "$GZ_LOCK"    # stale (owner gone) or forced
    fi
    procs=$(gz_other_procs)
    if [ -n "$procs" ] && [ "${GZ_LOCK_FORCE:-0}" != 1 ]; then
        echo "$(date +%F_%T) REFUSED: Gazebo or batch processes are already running here (no lock, started without one):" >&2
        echo "$procs" | cut -c1-160 | head -5 >&2
        echo "  Wait for them to finish, or set GZ_LOCK_FORCE=1 to take over (this kills them)." >&2
        return 1
    fi
    mkdir "$GZ_LOCK" 2>/dev/null || { echo "$(date +%F_%T) REFUSED: lost the race for $GZ_LOCK" >&2; return 1; }
    echo "pid=$$ label=$label since=$(date +%F_%T)" > "$GZ_LOCK/owner"
    trap 'gz_lock_release' EXIT
    trap 'exit 143' TERM
    trap 'exit 130' INT
    echo "$(date +%F_%T) Gazebo lock taken by $label (pid $$)"
}
