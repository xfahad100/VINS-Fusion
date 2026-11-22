#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
mkdir -p build-tests
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -Iinclude tests/test_health.cpp -o build-tests/test_health
./build-tests/test_health
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -Iinclude tests/test_reset_diagnostics.cpp -o build-tests/test_reset_diagnostics
./build-tests/test_reset_diagnostics
PYTHONDONTWRITEBYTECODE=1 python3 tests/test_oak_extrinsics.py

${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -Iinclude tests/test_feature_schedule.cpp -o build-tests/test_feature_schedule
./build-tests/test_feature_schedule
