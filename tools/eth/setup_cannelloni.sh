#!/bin/bash
set -euo pipefail

# Compatibility entrypoint; all bridge management lives in ethcan_tool.py.
SCRIPT_DIR="$(dirname "$(readlink -f "$0")")"
exec python3 "$SCRIPT_DIR/ethcan_tool.py" --setup "$@"
