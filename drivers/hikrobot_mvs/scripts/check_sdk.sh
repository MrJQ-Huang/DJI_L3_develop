#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
project_sdk="$project_root/drivers/hikrobot_mvs/MVS"

if [[ -n "${MVS_ROOT:-}" ]]; then
  sdk="$MVS_ROOT"
elif [[ -d "$project_sdk" ]]; then
  sdk="$project_sdk"
elif [[ -d /opt/MVS ]]; then
  sdk="/opt/MVS"
else
  sdk="$HOME/.local/opt/MVS-5.0.1"
fi

required=(
  "lib/64/libMvCameraControl.so"
  "Samples/64/Python/MvImport/MvCameraControl_class.py"
  "bin/MVS"
  "bin/Ip_Configurator"
)

for item in "${required[@]}"; do
  if [[ ! -e "$sdk/$item" ]]; then
    echo "Missing MVS component: $sdk/$item" >&2
    exit 1
  fi
done

echo "MVS SDK is ready: $(realpath "$sdk")"
echo "Run './run.sh probe' to enumerate the cameras."
