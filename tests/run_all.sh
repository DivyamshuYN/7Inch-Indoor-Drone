#!/usr/bin/env bash
# Run the whole suite against the bundled fake autopilot.
# No flight controller, no simulator, no hardware.
set -u
cd "$(dirname "$0")/.."
export PYTHONPATH="$PWD"

PY=${PYTHON:-python3}
pass=0; fail=0

for t in tests/test_*.py; do
    if "$PY" "$t"; then
        pass=$((pass+1))
    else
        fail=$((fail+1))
    fi
    echo
done

echo "================================"
echo " $pass passed, $fail failed"
echo "================================"
exit $(( fail > 0 ))
