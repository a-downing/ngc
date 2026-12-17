#!/usr/bin/env bash
# Linux Release replay, from the NGC root. Only the hardware-free test peer is used.
set -euo pipefail
git apply --check tools/atomic_planning_latency.patch
for variant in base poll wake base-stage poll-stage final-stage; do
    name=refill75-$variant
    d=build/$name
    s=$d/source
    python3 tools/atomic_planning_source.py --private-tempo --latency --directory "$name"
    case $variant in
        base*)
            git archive bdc92a3 src | tar -x -C "$s"
            git -C path_tempo archive 55547dd include src test | tar -x -C "$s/path_tempo"
            git apply --check --directory="$s" tools/atomic_planning_latency.patch
            git apply --directory="$s" tools/atomic_planning_latency.patch
            ;;
        poll*|wake)
            # Reproduce the first modification without the two setup polls.
            sed -i '/const auto n = pieces.size();/,/const auto rampLength =/{
                /settings.checkProgress(i);/d
            }' "$s/path_tempo/src/Spatial.h"
            sed -i '/offsets.push_back(0);/{n;N;s/.*/        for (const auto \&piece : pieces) {/;}' "$s/path_tempo/src/Spatial.h"
            ;;
    esac
    case $variant in
        *-stage) python3 tools/atomic_planning_stages.py "$s" ;;
        wake)
            git apply --check --directory="$s" tools/atomic_planning_wake.patch
            git apply --directory="$s" tools/atomic_planning_wake.patch
            ;;
    esac
    cmake -S "$s" -B "$d/bin" -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
    cmake --build "$d/bin" -j8 --target ngc_simulation_diagnostic ngc_ipc_test_peer
    python3 tools/atomic_planning_inputs.py "$d/runs"
    if [[ $variant == wake ]]; then
        cmake --build "$d/bin" -j8 --target ngc_ipc_tests
        (cd "$d/runs" && ../bin/ngc_ipc_tests ../bin/ngc_ipc_test_peer.exe --worker-wake)
    fi
done

for variant in base poll wake base-stage poll-stage final-stage; do
    d=build/refill75-$variant
    options=(--comparison "$variant")
    if [[ $variant == *-stage ]]; then
        options=(--comparison stage --stage-version "${variant%-stage}")
    fi
    python3 tools/atomic_planning_latency.py --root "$d" "${options[@]}" --repeat 2 "$d/results"
done

# Keep the baseline fixed. Compare final cancellation with and without signaling.
for d in build/refill75-{poll,wake}; do
    cp path_tempo/src/Spatial.h "$d/source/path_tempo/src/"
    cmake --build "$d/bin" -j8 --target ngc_simulation_diagnostic ngc_ipc_test_peer
done
out=build/refill75-poll
python3 tools/atomic_planning_refill.py build/refill75-{base,poll,wake} "$out/refill" --repeat 24
python3 tools/atomic_planning_latency_report.py build/refill75-{base,poll,wake}/results "$out/refill" > "$out/refill.csv"
python3 tools/atomic_planning_latency_report.py build/refill75-{base,poll,final}-stage/results > "$out/stages.csv"
python3 tools/atomic_planning_refill_report.py "$out/refill.csv"

# Link the allocation probe against the normal Release tree, outside the latency trials.
cmake --build build -j8 --target ngc_core
d=$out
flags=(-std=c++23 -O3 -DNDEBUG -Isrc -Isrc/include -Ipath_tempo/third_party/ruckig/include -isystem tomlplusplus/include)
libs=(build/libngc_core.a build/libngc_configuration.a build/path_tempo/libPathTempo.a build/path_tempo/third_party/ruckig/libruckig.a)
clang++ "${flags[@]}" -fno-access-control tools/atomic_planning_memory.cpp "${libs[@]}" -o "$d/memory"
"$d/memory" > "$d/layout.csv"
mkdir "$d/memory-runs"
cp -r "$d"/runs/{autoload,machine.toml,tool_table.txt,linear.nc,gentle.nc} "$d/memory-runs/"
sed -i '1a G0 X0 Y0' "$d/memory-runs/"*.nc
for f in linear gentle; do
    for m in shared worker; do
        (cd "$d/memory-runs" && ../memory "$f.nc" "$m" reset) > "$d/$f-$m.csv"
    done
done
awk 'NR==1 || FNR>1' "$d"/{linear,gentle}-{shared,worker}.csv > "$d/memory.csv"
