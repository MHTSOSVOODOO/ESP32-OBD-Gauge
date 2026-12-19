#!/bin/sh
# Build and run the SSM link simulation. The firmware sources are copied next
# to the test stand-ins so Ssm.cpp picks up the test LiveData.h / Arduino.h.
set -e
ROOT=$(cd "$(dirname "$0")/.." && pwd)
B=$(mktemp -d)
cp -r "$ROOT"/tests/ssm_sim/. "$B"/
for f in Ssm.cpp Ssm.h SsmProto.cpp SsmProto.h SsmDtcTable.h ElmParse.cpp ElmParse.h Pids.cpp Pids.h Config.h; do cp "$ROOT/firmware/OBDGauge/$f" "$B"/; done
g++ -std=c++17 -O1 -g -Wall -Wextra -Wno-unused-parameter -fsanitize=address,undefined \
    -I"$B" -o "$B/ssm_sim" "$B/sim.cpp" "$B/Ssm.cpp" "$B/SsmProto.cpp" "$B/ElmParse.cpp" "$B/Pids.cpp"
"$B/ssm_sim"
