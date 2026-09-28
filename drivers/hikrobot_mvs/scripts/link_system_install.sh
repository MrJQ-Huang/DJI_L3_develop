#!/usr/bin/env bash
set -euo pipefail

driver_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source_root="${1:-/opt/MVS}"
target="$driver_root/MVS"

source_root="$(realpath "$source_root")"
if [[ -f "$source_root/lib/64/libMvCameraControl.so" ]] && \
   [[ -f "$source_root/Samples/64/Python/MvImport/MvCameraControl_class.py" ]]; then
  :
elif [[ -f "$source_root/lib/aarch64/libMvCameraControl.so" ]] && \
     [[ -f "$source_root/Samples/aarch64/Python/MvImport/MvCameraControl_class.py" ]]; then
  :
else
  echo "Not a complete MVS SDK directory: $source_root" >&2
  exit 1
fi

if [[ -e "$target" && ! -L "$target" ]]; then
  echo "$target already exists and is not a symbolic link; leaving it unchanged." >&2
  exit 1
fi

ln -sfn "$source_root" "$target"
echo "Project MVS link: $target -> $source_root"
