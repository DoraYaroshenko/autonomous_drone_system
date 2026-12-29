# Shared setup for the script tests; sourced, not run.
# Moves to the repository root and creates a temporary folder, removed on exit.
cd "$(dirname "${BASH_SOURCE[0]}")/../.." || exit 1

BUILD=build/default
SIM=$BUILD/Simulator/simulator_team
MC=$BUILD/MissionControl/MissionControl_team.so
ALGO=$BUILD/Algorithm/Algorithm_team.so
FAULTY=$BUILD/tests/Algorithm_Faulty.so
SMALL_SIM=inputs/test_threads_sim.yaml   # one short run

for f in "$SIM" "$MC" "$ALGO" "$FAULTY"; do
    if [ ! -f "$f" ]; then
        echo "Missing $f. Build first: cmake --preset default && cmake --build --preset default"
        exit 1
    fi
done

TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT

failures=0
pass() { echo "PASS  $*"; }
fail() { echo "FAIL  $*"; failures=$((failures + 1)); }

# Print the result and exit non-zero if anything failed.
finish() {
    echo "$failures check(s) failed"
    [ "$failures" -eq 0 ]
    exit
}
