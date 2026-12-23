#!/usr/bin/env bash
# Makes clients/rko-lio/.venv, separate from the KISS-ICP one: RKO-LIO wants numpy 2.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VENV_DIR="$ROOT_DIR/.venv"

python3 -m venv "$VENV_DIR"
"$VENV_DIR/bin/python" -m pip install --quiet --upgrade pip
"$VENV_DIR/bin/pip" install --quiet -e "$ROOT_DIR[test]"

echo "RKO-LIO environment ready: $VENV_DIR"
