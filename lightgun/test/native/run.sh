#!/bin/sh
# EN: Builds and runs the PC tests (needs g++). / IT: Compila ed esegue le prove su PC (serve g++).
set -e
cd "$(dirname "$0")/../.."
out="${TMPDIR:-/tmp}/openfire_test_screen_quad"
g++ -std=gnu++2b -O2 -Wall -Wextra -Wno-unused-parameter \
    -DUSE_SQUARE_ADVANCED -DUSE_PERSPECTIVE_ADVANCED \
    -Itest/native/stub -Ilib/OpenFIREScreenQuad -Ilib/OpenFIREPosition \
    test/native/test_screen_quad.cpp \
    lib/OpenFIREScreenQuad/OpenFIREScreenQuad.cpp \
    lib/OpenFIREPosition/OpenFIRE_Square_Advanced.cpp \
    lib/OpenFIREPosition/OpenFIRE_Perspective_Advanced.cpp \
    -o "$out"
exec "$out"
