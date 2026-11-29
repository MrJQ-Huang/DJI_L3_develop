#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
build="$root/build/ptp-master"
mkdir -p "$build"
curl --fail --location --retry 3 --connect-timeout 10 --max-time 120 \
  https://codeload.github.com/richardcochran/linuxptp/tar.gz/refs/tags/v4.0 \
  -o "$build/linuxptp-v4.0.tar.gz"
printf '%s  %s\n' \
  d27d5ef296bb3d285e22e69f75ae023b4b42a2f4655130d6d390d8afcbc3d933 \
  "$build/linuxptp-v4.0.tar.gz" | sha256sum --check
# A clean temporary source tree makes repeated builds safe.
source_dir="$(mktemp -d "$build/source.XXXXXX")"
trap 'rm -rf "$source_dir"' EXIT
tar -xzf "$build/linuxptp-v4.0.tar.gz" -C "$source_dir" --strip-components=1
patch --directory="$source_dir" -p1 < "$root/config/linuxptp-nontsn.patch"
make -C "$source_dir" -j2 ptp4l
install -m 755 "$source_dir/ptp4l" "$build/agps-ptp4l-at128"
echo "Built $build/agps-ptp4l-at128; the system camera ptp4l was not replaced."
