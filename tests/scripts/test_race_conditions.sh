#!/bin/bash
# Logical thread safety: a run with 1 thread and a run with 50 threads must
# produce identical results.
# usage: test_race_conditions.sh [simulation.yaml]
source "$(dirname "$0")/common.sh"
SIM_FILE=${1:-inputs/simulation.yaml}

# usage: run <num_threads>; results end up in $TMP/<num_threads>/competition_<time>
run() {
    mkdir "$TMP/$1"
    cp "$ALGO" "$FAULTY" "$TMP/$1/"
    "$SIM" -competition simulation="$SIM_FILE" mission_control="$MC" \
        algorithms_folder="$TMP/$1" num_threads="$1" > /dev/null || fail "run with $1 thread(s) failed"
}

run 1
run 50

# Only the generation timestamp may differ.
if diff -r -I "generated_at_utc" "$TMP"/1/competition_* "$TMP"/50/competition_* > "$TMP/diff.txt"; then
    pass "1-thread and 50-thread results are identical ($SIM_FILE)"
else
    fail "results differ between 1 and 50 threads"
    head -n 30 "$TMP/diff.txt"
fi

finish
