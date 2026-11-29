#!/usr/bin/env bash
set -euo pipefail
project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
sdk_root="${1:-$project_root/.deps/HesaiLidar_SDK_2.0}"
expected=534c707846a810e8211b93446f878dbf415f7000
owned="$project_root/calibration_system/integrated_calibration/drivers/hesai_at128"
if [[ ! -e "$sdk_root" ]]; then
  mkdir -p "$(dirname "$sdk_root")"
  git -c http.lowSpeedLimit=1000 -c http.lowSpeedTime=60 clone --branch v2.0.12 --depth 1 --recurse-submodules \
    https://github.com/HesaiTechnology/HesaiLidar_SDK_2.0.git "$sdk_root"
fi
sdk_root="$(cd "$sdk_root" && pwd)"
actual="$(git -c safe.directory="$sdk_root" -C "$sdk_root" rev-parse HEAD)"
[[ "$actual" == "$expected" ]] || { echo "Hesai SDK版本不符，要求v2.0.12/$expected" >&2; exit 1; }
[[ -f "$sdk_root/driver/hesai_lidar_sdk.hpp" ]] || exit 1
if [[ -L "$owned/SDK" ]]; then
  [[ "$(readlink -f "$owned/SDK")" == "$sdk_root" ]] || { echo "SDK链接已指向其他目录，请先核对" >&2; exit 1; }
elif [[ -e "$owned/SDK" ]]; then
  echo "SDK目录已存在，不覆盖" >&2; exit 1
else
  ln -s "$sdk_root" "$owned/SDK"
fi
# This small factory correction is owned device configuration, not an SDK binary.
factory_file="$owned/config/at128/AT37CB509C33CD54_angle.dat"
target_file="$sdk_root/correction/angle_correction/AT128P_192.168.1.202_Angle_Correction.dat"
if ! cmp -s "$factory_file" "$target_file"; then
  install -m 644 "$factory_file" "$target_file"
fi
echo "Hesai SDK已准备：$owned/SDK -> $sdk_root"
