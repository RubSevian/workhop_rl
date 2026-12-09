#!/usr/bin/env bash
## @file test_r3.sh
# @brief Run the selected R3 native and contract regressions.
set -eo pipefail
R3_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
python3 "$R3_ROOT/scripts/verify_r3.py"
bash "$R3_ROOT/scripts/test_r2.sh"
