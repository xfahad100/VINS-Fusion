#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
mkdir -p build-tests
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -pthread -Iinclude tests/test_health.cpp -o build-tests/test_health
./build-tests/test_health
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -pthread -Iinclude tests/test_stereo_grace.cpp -o build-tests/test_stereo_grace
./build-tests/test_stereo_grace
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -pthread -Iinclude tests/test_bias_anchor.cpp -o build-tests/test_bias_anchor
./build-tests/test_bias_anchor
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -pthread -Iinclude tests/test_left_only_features.cpp -o build-tests/test_left_only_features
./build-tests/test_left_only_features
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -pthread -Iinclude tests/test_reset_diagnostics.cpp -o build-tests/test_reset_diagnostics
./build-tests/test_reset_diagnostics
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -pthread -Iinclude tests/test_session_log.cpp -o build-tests/test_session_log
./build-tests/test_session_log
PYTHONDONTWRITEBYTECODE=1 python3 tests/test_oak_extrinsics.py

${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -Iinclude tests/test_feature_schedule.cpp -o build-tests/test_feature_schedule
./build-tests/test_feature_schedule
${CXX:-g++} -std=c++14 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -Iinclude tests/test_vision_motion.cpp -o build-tests/test_vision_motion
./build-tests/test_vision_motion
