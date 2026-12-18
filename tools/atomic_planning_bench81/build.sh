#!/usr/bin/env bash
# Run from the repository root after building the fresh unmodified Release tree.
set -eu
b=${1:?expected Release directory}
t=tools/atomic_planning_bench81
p="$b/perf"
mkdir "$p"
python3 "$t/instrument.py" "$p"
cp "$t/Bench.h" "$p/source/src/include/"
cmake -S "$p/source" -B "$p/bin" -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++
python3 tools/atomic_planning_validation.py --root "$p" prepare >"$p/hashes"
diff docs/atomic_planning_validation.sha256 "$p/hashes"
cmake --build "$p/bin" -j8 --target ngc_simulation_diagnostic ngc_ipc_test_peer

python3 "$t/diagnose.py" "$b/rejection.cpp"
sed 's/sparse ? 5000 : 10/sparse ? 5000 : 100/' tools/atomic_planning_validation.cpp > "$b/sparse.cpp"
compile_runner() {
    local output=$1
    shift
    clang++ -Isrc -Isrc/include -Ipath_tempo/third_party/ruckig/include -isystem tomlplusplus/include \
        -O3 -DNDEBUG -std=c++23 -Wall -Wextra "$@" -o "$p/$output" \
        "$b/libngc_core.a" "$b/libngc_configuration.a" "$b/path_tempo/libPathTempo.a" \
        "$b/path_tempo/third_party/ruckig/libruckig.a"
}
compile_runner light-probe tools/atomic_planning_validation.cpp
compile_runner reject-probe tools/atomic_planning_validation.cpp "$b/rejection.cpp"
compile_runner sparse-probe "$b/sparse.cpp"
