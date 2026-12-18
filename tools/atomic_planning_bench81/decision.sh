set -e
b=$(realpath "$1")
d="$b/decision15"
mkdir "$d"
python3 tools/atomic_planning_bench81/diagnose.py "$d/rejection.cpp"
python3 tools/atomic_planning_bench81/decision.py "$d"
clang++ -DNGC_TEST_DIR=\"$b/test-fixtures\" -Isrc -Isrc/include -Ipath_tempo/include \
    -Ipath_tempo/third_party/ruckig/include -isystem tomlplusplus/include \
    -O3 -DNDEBUG -std=c++23 -Wall -Wextra "$d/cam.cpp" "$d/rejection.cpp" "$d/coord.cpp" \
    -o "$d/replay" "$b/libngc_core.a" "$b/libngc_configuration.a" \
    "$b/path_tempo/libPathTempo.a" "$b/path_tempo/third_party/ruckig/libruckig.a"
mkdir "$d/through" "$d/rest"
(cd "$d/through" && ../replay > order 2> log)
(cd "$d/rest" && ../replay force > order 2> log)
diff "$d/through/order" "$d/rest/order"
