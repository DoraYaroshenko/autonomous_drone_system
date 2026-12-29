#!/bin/bash
# The simulator must not start more threads than it has work for.
# Two plugins with one run each: 2 loader threads, then 2 simulation threads,
# even when 10 are requested. With num_threads=1 only the main thread is used.
source "$(dirname "$0")/common.sh"

if ! command -v strace > /dev/null; then
    echo "strace is required: sudo apt-get install strace"
    exit 1
fi

mkdir "$TMP/algos"
cp "$ALGO" "$FAULTY" "$TMP/algos/"

# usage: expect_threads <num_threads> <expected number of extra threads>
expect_threads() {
    local requested=$1 expected=$2 trace="$TMP/trace_$1" started
    mkdir "$trace"
    # -ff writes one trace file per thread, including the main one.
    if ! strace -ff -e trace=none -o "$trace/t" "$SIM" -competition simulation="$SMALL_SIM" \
        mission_control="$MC" algorithms_folder="$TMP/algos" num_threads="$requested" > /dev/null; then
        fail "num_threads=$requested: the simulator or strace failed"
        return
    fi
    started=$(($(ls "$trace" | wc -l) - 1))
    if [ "$started" -eq "$expected" ]; then
        pass "num_threads=$requested started $started extra thread(s)"
    else
        fail "num_threads=$requested started $started extra thread(s), expected $expected"
    fi
}

expect_threads 1 0
expect_threads 10 4

finish
