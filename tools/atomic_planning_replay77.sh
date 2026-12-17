#!/usr/bin/env bash
set -euo pipefail
name=${1:-supply77}
d=build/$name
s=$d/source
git apply --check tools/atomic_planning_latency.patch
python3 tools/atomic_planning_source.py --private-tempo --latency --directory "$name"
git archive e206145 src | tar -x -C "$s"
git -C path_tempo archive 4bc4b55 include src test | tar -x -C "$s/path_tempo"
git apply --check --directory="$s" tools/atomic_planning_latency.patch
git apply --directory="$s" tools/atomic_planning_latency.patch
python3 tools/atomic_planning_inputs.py "$d/runs"
cmake -S "$s" -B "$d/bin" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
cmake --build "$d/bin" -j8 --target ngc_simulation_diagnostic ngc_ipc_test_peer
cp "$d/bin/ngc_simulation_diagnostic" "$d/base"
cp -r "$s" "$d/latency"
python3 tools/atomic_planning_trials76.py --root "$d" sweep
python3 tools/atomic_planning_latency.py --root "$d" --comparison base --repeat 2 "$d/base-controls"
python3 tools/atomic_planning_supply77.py "$s"
cmake --build "$d/bin" -j8 --target ngc_simulation_diagnostic
cp "$d/bin/ngc_simulation_diagnostic" "$d/trace"
cp -r "$s" "$d/instrumented"

# Build the independent trace variants, then the light observer.
build_variant() {
    cmake --build "$d/bin" -j8 --target ngc_simulation_diagnostic
    cp "$d/bin/ngc_simulation_diagnostic" "$d/$1"
}
python3 tools/atomic_planning_variant77.py "$s" proof
build_variant proof
cmake --build "$d/bin" -j8 --target ngc_window_pool_tests
timeout 180 "$d/bin/ngc_window_pool_tests" > "$d/proof-tests.log"
cp "$d/instrumented/src/"{TrajectoryCompiler,PlanningWindowPool}.cpp "$s/src/"
python3 tools/atomic_planning_variant77.py "$s" input
build_variant input
flags=(-std=c++23 -O3 -DNDEBUG -I"$s/src" -I"$s/src/include" -I"$s/path_tempo/third_party/ruckig/include" -isystem tomlplusplus/include)
clang++ "${flags[@]}" tools/atomic_planning_input_wake.cpp -o "$d/signal-test"
timeout 30 "$d/signal-test"
git archive e206145 src | tar -x -C "$s"
cp "$d/latency/tools/ngc_simulation_diagnostic.cpp" "$s/tools/"
cp "$d/latency/src/include/LatencyProbe.h" "$s/src/include/"
cp "$d/latency/src/include/machine/ExecutorDemandController.h" "$s/src/include/machine/"
build_variant light

cp "$d/trace" "$d/repeat"
python3 tools/atomic_planning_trials76.py --root "$d" supply
python3 tools/atomic_planning_trials76.py --root "$d" responses
python3 tools/atomic_planning_trials76.py --root "$d" starvation

# Keep intrusive cancellation and allocation probes separate.
cp -r "$d/latency/"{src,tools} "$s/"
python3 tools/atomic_planning_stages.py "$s"
cmake --build "$d/bin" -j8 --target ngc_simulation_diagnostic
python3 tools/atomic_planning_latency.py --root "$d" --comparison stage --stage-version final --repeat 2 "$d/stages"
flags=(-std=c++23 -O3 -DNDEBUG -Isrc -Isrc/include -Ipath_tempo/third_party/ruckig/include -isystem tomlplusplus/include)
libs=(build/libngc_core.a build/libngc_configuration.a build/path_tempo/libPathTempo.a build/path_tempo/third_party/ruckig/libruckig.a)
clang++ "${flags[@]}" -fno-access-control tools/atomic_planning_memory.cpp "${libs[@]}" -o "$d/memory"
mkdir "$d/memory-runs"
cp -r "$d"/runs/{autoload,machine.toml,tool_table.txt,linear.nc,gentle.nc} "$d/memory-runs/"
sed -i '1a G0 X0 Y0' "$d/memory-runs/"*.nc
for f in linear gentle; do
    for m in shared worker; do
        (cd "$d/memory-runs" && ../memory "$f.nc" "$m" reset) > "$d/$f-$m.csv"
    done
done
awk 'NR==1 || FNR>1' "$d"/{linear,gentle}-{shared,worker}.csv > "$d/memory.csv"


# Exercise the two experimental paths in private copies.
for variant in input proof; do
    test_source="$d/$variant-check/source"
    mkdir -p "$test_source"
    cp -r "$d/instrumented/src" "$test_source/"
    python3 tools/atomic_planning_variant77.py "$test_source" "$variant"
    flags=(-std=c++23 -O3 -DNDEBUG -I"$test_source/src" -I"$test_source/src/include" -I"$d/source/path_tempo/third_party/ruckig/include" -isystem tomlplusplus/include)
    if [[ $variant == input ]]; then
        flags+=(-DCHECK_INPUT -fno-access-control)
    else
        flags+=(-ffunction-sections -Wl,--gc-sections -I"$d/source/path_tempo/include" "$test_source/src/TrajectoryCompiler.cpp")
    fi
    clang++ "${flags[@]}" tools/atomic_planning_check77.cpp build/libngc_core.a build/libngc_configuration.a build/path_tempo/libPathTempo.a build/path_tempo/third_party/ruckig/libruckig.a -o "$d/$variant-check/test"
    timeout 30 "$d/$variant-check/test"
done

python3 -B tools/atomic_planning_report76.py --root "$d" --supply

# Repeat with reversed variant order and no synchronous arm.
python3 tools/atomic_planning_trials76.py --root "$d" confirmation
python3 -B tools/atomic_planning_report76.py --root "$d" --confirmation
