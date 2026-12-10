#!/bin/bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
if [ ! -f "$ROOT/outputs/index.html" ]; then
  bash "$ROOT/optimization/run.sh" all
fi
open "$ROOT/outputs/index.html"
