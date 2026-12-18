#!/usr/bin/env bash
# The deterministic decision replay is also part of the normal pool suite.
set -eu
b=$(realpath "${1:?expected Release directory}")
"$b/ngc_window_pool_tests" --decision15
