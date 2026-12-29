# Autonomous Drone Simulation Framework

![build](https://github.com/DoraYaroshenko/autonomous_drone_system/actions/workflows/build.yml/badge.svg)

A C++20 simulator for drones that map unknown 3D environments with LiDAR.
Mapping algorithms and mission controls are plugins (`.so` files) loaded at runtime,
so different implementations can be compared on the same maps, in parallel.

Advanced Topics in Programming, Tel Aviv University. Pair project by Dora Yaroshenko and Lilac Gil-Ad.

## Architecture

```mermaid
flowchart LR
    Sim[Simulator] -->|dlopen| MC[MissionControl .so]
    Sim -->|dlopen| Alg[Mapping algorithm .so]
    MC --> Drone[Drone control]
    Drone -->|asks for next step| Alg
    Drone --> GPS[Mock GPS] & Lidar[Mock LiDAR] & Move[Mock movement]
    Drone -->|writes scans| Map[Output map]
    Sim --> Cmp[Map comparison]
    Map --> Cmp
    Cmp --> Score[Score 0-100]
```

| Folder | Contents |
|---|---|
| `Simulator/` | Command line, plugin loading, worker threads, mock sensors, scoring |
| `MissionControl/` | Mission control plugin: runs one mission and controls the drone |
| `Algorithm/` | Mapping algorithm plugin: decides where to fly and scan next |
| `common/` | Interfaces shared by the simulator and the plugins |
| `UserCommon/` | Shared utilities: collision checks, orientation math, logging |
| `inputs/` | Maps, drones, LiDARs and missions to run |
| `tests/` | Unit tests and script tests |

## Features

- **Plugin architecture:** algorithms and mission controls register themselves when loaded with `dlopen`
- **Two modes:** comparative (one algorithm, many mission controls) and competition (one mission control, many algorithms)
- **Concurrent runs:** simulations run on up to N worker threads, and results don't depend on the thread count
- **Fault isolation:** an algorithm that crashes the drone is reported as failed, and the others keep running
- **Type-safe units:** lengths and angles use [mp-units](https://github.com/mpusz/mp-units), so mixing them up is a compile error
- **Strict build:** `-Wall -Wextra -Werror -pedantic`

## Build

The easiest way is the included dev container: open the folder in VS Code and run
**Dev Containers: Reopen in Container**. Otherwise you need Linux, GCC 13, CMake, Ninja,
and [vcpkg](https://github.com/microsoft/vcpkg) with `VCPKG_ROOT` set.

```bash
cmake --preset default
cmake --build --preset default
```

To build one part, add `--target simulator_team`, `--target Algorithm_team` or `--target MissionControl_team`.

## Run

Competition: compare all the algorithms in a folder.

```bash
./build/default/Simulator/simulator_team -competition \
    simulation=inputs/simulation.yaml \
    mission_control=build/default/MissionControl/MissionControl_team.so \
    algorithms_folder=build/default/Algorithm \
    num_threads=4
```

Comparative: compare all the mission controls in a folder.

```bash
./build/default/Simulator/simulator_team -comparative \
    simulation=inputs/simulation.yaml \
    mission_control_folder=build/default/MissionControl \
    algorithm=build/default/Algorithm/Algorithm_team.so \
    num_threads=4
```

Results are written to a new timestamped folder inside the plugin folder: a summary report,
a detailed report for each plugin, the maps the drones built (`.npy`) and error logs.

- `num_threads` is optional; the default is a single thread.
- `-verbose` also writes every drone movement and scan to `*_drone_logs.jsonl`.

## Testing

```bash
ctest --test-dir build/default --output-on-failure   # GoogleTest unit tests
bash tests/scripts/test_args.sh                      # command-line validation and exit codes
bash tests/scripts/test_threading.sh                 # no more threads than needed (uses strace)
bash tests/scripts/test_exceptions.sh                # a crashing algorithm doesn't affect others
bash tests/scripts/test_race_conditions.sh           # 1-thread and 50-thread results must match
```
