#!/usr/bin/env bash
set -euo pipefail
d=build/refill76
s=$d/source
git apply --check tools/atomic_planning_latency.patch
python3 tools/atomic_planning_source.py --private-tempo --latency --directory refill76
git archive d3cd1d4 src | tar -x -C "$s"
git -C path_tempo archive 4bc4b55 include src test | tar -x -C "$s/path_tempo"
git apply --check --directory="$s" tools/atomic_planning_latency.patch
git apply --directory="$s" tools/atomic_planning_latency.patch
python3 tools/atomic_planning_inputs.py "$d/runs"
cmake -S "$s" -B "$d/bin" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
cmake --build "$d/bin" -j8 --target ngc_simulation_diagnostic ngc_ipc_test_peer
cp "$d/bin/ngc_simulation_diagnostic" "$d/base"
cp -r "$s" "$d/latency"
python3 tools/atomic_planning_latency.py --root "$d" --comparison base --repeat 2 "$d/base-controls"

build_variant() {
    cmake --build "$d/bin" -j8 --target ngc_simulation_diagnostic
    cp "$d/bin/ngc_simulation_diagnostic" "$d/$1"
}
restore_latency() {
    cp -r "$d/latency/src" "$d/latency/tools" "$s/"
}
input_wake() {
    git apply --check --directory="$s" tools/atomic_planning_input_wake.patch
    git apply --directory="$s" tools/atomic_planning_input_wake.patch
}
trials() {
    python3 tools/atomic_planning_trials76.py --root "$d" "$1"
}

python3 tools/atomic_planning_timeline.py "$s"
build_variant trace
trials phase
input_wake
build_variant detail
trials control
restore_latency
input_wake
build_variant trial
clang++ -std=c++23 -O3 -DNDEBUG -I"$s/src" -I"$s/src/include" -I"$s/path_tempo/third_party/ruckig/include" -isystem tomlplusplus/include tools/atomic_planning_input_wake.cpp -o "$d/signal-test"
timeout 30 "$d/signal-test"

trials main
trials long
python3 tools/atomic_planning_latency.py --root "$d" --comparison poll --repeat 2 "$d/trial-controls"
restore_latency
python3 tools/atomic_planning_timeline.py "$s" --guard
build_variant guarded
trials guard
trials normal

# Repeat with just the demand probe and diagnostic observer.
git archive d3cd1d4 src | tar -x -C "$s"
cp "$d/latency/tools/ngc_simulation_diagnostic.cpp" "$s/tools/"
cp "$d/latency/src/include/LatencyProbe.h" "$s/src/include/"
cp "$d/latency/src/include/machine/ExecutorDemandController.h" "$s/src/include/machine/"
cmake --build "$d/bin" -j8 --target ngc_simulation_diagnostic
cp "$d/bin/ngc_simulation_diagnostic" "$d/light"
python3 tools/atomic_planning_trials76.py --root "$d" observer
trials late
python3 tools/atomic_planning_report76.py --root "$d"
