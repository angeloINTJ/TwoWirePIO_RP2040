#!/bin/sh
# Builds WirePIOTransport for the PC against the stand-ins in test/host/stubs
# and runs the tests of the shared I2C program, under AddressSanitizer and
# UndefinedBehaviorSanitizer. Exits 0 only if every check passes.
set -eu
cd "$(dirname "$0")/../.."
mkdir -p test/host/build
# -fpermissive: the transport stores pointers in 32-bit DMA registers, exact on the
# RP2040 and truncated on a 64-bit PC. These tests never start a transfer, so the
# truncated values are written to the fake registers and never used.
c++ -std=c++20 -fpermissive -Wall -Wextra -g -O0 -fsanitize=address,undefined -fno-omit-frame-pointer \
    -DPICO_STDLIB_H -I test/host/stubs -I src \
    src/WirePIOTransport.cpp test/host/pico_stub.cpp test/host/test_shared_program.cpp \
    -o test/host/build/test_shared_program
ASAN_OPTIONS=detect_leaks=0 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
    test/host/build/test_shared_program
