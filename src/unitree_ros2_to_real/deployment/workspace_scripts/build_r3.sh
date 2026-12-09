#!/usr/bin/env bash
## @file build_r3.sh
# @brief Verify R3 source contracts and build the canonical real stack.
set -eo pipefail
R3_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
python3 "$R3_ROOT/scripts/verify_r3.py"
bash "$R3_ROOT/scripts/build_r2.sh"
