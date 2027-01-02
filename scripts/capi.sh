#!/usr/bin/env bash
# Build the C-ABI shared library (embed/capi.mojo, header embed/ludens.h) with the flags of scripts/target_flags.py.
# The one place that does: `pixi run capi`, the wheel, test_capi and the FMA parity probe call it.
#
# Usage: capi.sh [OUT]      (default build/libludens.so; the packages in build/ must be up to date)
set -euo pipefail
cd "$(dirname "$0")/.."
read -ra FLAGS <<< "$(python3 scripts/target_flags.py)"
mojo build --emit shared-lib "${FLAGS[@]}" -I build -o "${1:-build/libludens.so}" embed/capi.mojo
