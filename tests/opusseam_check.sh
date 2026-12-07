#!/usr/bin/env bash
#
# Reproducible build + run of the Opusfile seam cross-fade /
# correlation-guided phase alignment / seam quality ledger test suite
# (include/opusfile_seam.h, src/opusseam.c, tests/opusseam_test.c).
#
# The seam module is pure C (libm only) and needs no libopus or libogg,
# so this works in a minimal toolchain. The same suite is wired into
# CMake (ctest target opusseam_test) and the Autotools build
# (make check: tests/opusseam_test).
#
# Exit code is the test suite exit code; the 1000-seam performance gate
# and every boundary case are asserted inside tests/opusseam_test.c.
set -euo pipefail

cd "$(dirname "$0")/.."

CC="${CC:-cc}"
TEST_CFLAGS="${CFLAGS:--std=c11 -O2 -Wall -Wextra}"

echo "==> [1/3] strict C89 pedantic build of src/opusseam.c"
"$CC" -std=c89 -pedantic -Wall -Wextra -Werror -Iinclude \
    -c src/opusseam.c -o /tmp/opusseam_c89_check.o

echo "==> [2/3] build tests/opusseam_test (C11, warnings as errors)"
"$CC" $TEST_CFLAGS -Werror -Iinclude \
    tests/opusseam_test.c src/opusseam.c -lm \
    -o /tmp/opusseam_test_check

echo "==> [3/3] run tests/opusseam_test"
/tmp/opusseam_test_check

echo "==> seam check passed; ledger sample:"
if [ -f /tmp/opusseam_chain_1000.csv ]; then
    wc -l /tmp/opusseam_chain_1000.csv
    head -n 2 /tmp/opusseam_chain_1000.csv
fi
