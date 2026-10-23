#!/bin/sh
# Host tests with a fake serial port and a fake BMS (no hardware, no Arduino): sh test/host/run.sh
set -e
cd "$(dirname "$0")"
for t in test_frames test_settings; do
    g++ -g -fsanitize=address,undefined -fno-sanitize=alignment -std=gnu++17 -Wall -Wextra -Wno-missing-field-initializers \
        -Wno-unused-function -Wno-unused-variable -Istubs -I../../include $t.cpp ../../src/jbdbms.cpp -o /tmp/$t.$$
    /tmp/$t.$$
    rm -f /tmp/$t.$$
done
