#!/usr/bin/env bash
set -u; pass=0; fail=0; here="$(cd "$(dirname "$0")" && pwd)"
run() { echo; echo "──── $1 ────"
    if python3 "${here}/$1"; then pass=$((pass+1)); else fail=$((fail+1)); fi; }
run test_block_b.py
run test_block_c.py
run test_block_f.py
run test_block_g.py
echo; echo "================================="; echo " SUMMARY: ${pass} passed, ${fail} failed"
echo "================================="; exit ${fail}
