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

if [[ -f "$sdk/lib/64/libMvCameraControl.so" ]] && \
   [[ -f "$sdk/Samples/64/Python/MvImport/MvCameraControl_class.py" ]]; then
  library_dir="$sdk/lib/64"
  python_dir="$sdk/Samples/64/Python/MvImport"
elif [[ -f "$sdk/lib/aarch64/libMvCameraControl.so" ]] && \
     [[ -f "$sdk/Samples/aarch64/Python/MvImport/MvCameraControl_class.py" ]]; then
  library_dir="$sdk/lib/aarch64"
  python_dir="$sdk/Samples/aarch64/Python/MvImport"
else
  echo "Missing MVS SDK library or Python API under: $sdk" >&2
  exit 1
fi

for item in "bin/MVS" "bin/Ip_Configurator"; do
  if [[ ! -e "$sdk/$item" ]]; then
    echo "Missing MVS component: $sdk/$item" >&2
    exit 1
  fi
done

echo "MVS SDK is ready: $(realpath "$sdk")"
echo "MVS library directory: $library_dir"
echo "MVS Python API directory: $python_dir"
echo "Run './run.sh probe' to enumerate the cameras."
