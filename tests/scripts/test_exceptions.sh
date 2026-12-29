#!/bin/bash
# An algorithm that crashes the drone must be reported as failed without
# affecting the other algorithm in the same competition.
source "$(dirname "$0")/common.sh"

mkdir "$TMP/algos"
cp "$ALGO" "$FAULTY" "$TMP/algos/"

if "$SIM" -competition simulation="$SMALL_SIM" mission_control="$MC" \
    algorithms_folder="$TMP/algos" num_threads=2 > /dev/null; then
    pass "simulator finished normally"
else
    fail "simulator exited with $?"
fi

out=$(echo "$TMP"/algos/competition_*)
report=$out/competitive_report.yaml

# usage: check <description> <command...>
check() {
    local description=$1
    shift
    if "$@" > /dev/null 2>&1; then pass "$description"; else fail "$description"; fi
}

no_error_file() { ! ls "$out"/Algorithm_team_*.error; }

check "faulty algorithm is listed under errors" grep -E "errors: \[Algorithm_Faulty\.so\]" "$report"
check "its collision is logged" grep "Collision detected:" "$out"/Algorithm_Faulty_*.error
check "the other algorithm still gets a score" grep -A1 "algorithm: Algorithm_team.so" "$report"
check "the other algorithm has no error file" no_error_file

if [ "$failures" -ne 0 ] && [ -f "$report" ]; then cat "$report"; fi
finish
