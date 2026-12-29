#!/bin/bash
# Command-line validation: checks the exit code and the message of each case.
source "$(dirname "$0")/common.sh"

# The simulator writes results next to the plugins, so work on copies.
mkdir "$TMP/mcs" "$TMP/algos" "$TMP/empty"
cp "$MC" "$TMP/mcs/"
cp "$ALGO" "$TMP/algos/"
touch "$TMP/not_a_plugin.so" "$TMP/empty.yaml"

# usage: expect_exit <expected_code> <expected_text> <args...>
expect_exit() {
    local expected=$1 text=$2 output actual
    shift 2
    output=$("$SIM" "$@" 2>&1)
    actual=$?
    if [ "$actual" -ne "$expected" ]; then
        fail "expected exit $expected, got $actual: $*"
    elif ! grep -qF -- "$text" <<< "$output"; then
        fail "output does not contain '$text': $*"
    else
        pass "(exit $actual) $text"
    fi
}

sim=simulation=$SMALL_SIM
mcs=mission_control_folder=$TMP/mcs
algo=algorithm=$ALGO
mc=mission_control=$MC
algos=algorithms_folder=$TMP/algos

echo "== Valid runs, arguments in any order, optional num_threads"
expect_exit 0 "Mode: Comparative" -comparative "$sim" "$mcs" "$algo"
expect_exit 0 "Mode: Comparative" "$algo" num_threads=2 "$mcs" -comparative "$sim"
expect_exit 0 "Mode: Competitive" "$algos" "$sim" -competition "$mc"

echo "== Missing arguments"
expect_exit 1 "Missing mode argument" "$sim" "$mcs" "$algo"
expect_exit 1 "Missing mandatory argument: simulation" -comparative "$mcs" "$algo"
expect_exit 1 "comparative mode: algorithm=" -comparative "$sim" "$mcs"
expect_exit 1 "comparative mode: mission_control_folder=" -comparative "$sim" "$algo"
expect_exit 1 "competition mode: algorithms_folder=" -competition "$sim" "$mc"
expect_exit 1 "competition mode: mission_control=" -competition "$sim" "$algos"

echo "== Unsupported or conflicting arguments"
expect_exit 1 "Unsupported arguments provided: bad_arg=1 -weird_flag" -comparative "$sim" "$mcs" "$algo" bad_arg=1 -weird_flag
expect_exit 1 "Duplicate arg: simulation" -comparative "$sim" "$sim" "$mcs" "$algo"
expect_exit 1 "Cannot specify both" -comparative -competition "$sim" "$mcs" "$algo"
expect_exit 1 "Unsupported arguments for comparative mode" -comparative "$sim" "$mcs" "$algo" "$mc"
expect_exit 1 "Unsupported arguments for competition mode" -competition "$sim" "$mc" "$algos" "$algo"
for n in 0 -1 abc 2x; do
    expect_exit 1 "Invalid value for num_threads: $n" -comparative "$sim" "$mcs" "$algo" num_threads=$n
done

echo "== Bad files and folders"
expect_exit 1 "Simulation file does not exist" -comparative simulation="$TMP/none.yaml" "$mcs" "$algo"
expect_exit 1 "Failed to parse simulation configuration" -comparative simulation="$TMP/empty.yaml" "$mcs" "$algo"
expect_exit 1 "algorithm file does not exist" -comparative "$sim" "$mcs" algorithm="$TMP/none.so"
expect_exit 1 "Error loading plugin" -comparative "$sim" "$mcs" algorithm="$TMP/not_a_plugin.so"
expect_exit 1 "mission_control_folder does not exist" -comparative "$sim" mission_control_folder="$TMP/none" "$algo"
expect_exit 1 "No .so files found in mission_control_folder" -comparative "$sim" mission_control_folder="$TMP/empty" "$algo"
expect_exit 1 "No .so files found in algorithms_folder" -competition "$sim" "$mc" algorithms_folder="$TMP/empty"

finish
