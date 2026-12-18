#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
python3 -c 'import numpy,lz4.frame' 2>/dev/null || python3 -m pip install -r requirements-win.txt
exec python3 -m web_console.server "$@"
