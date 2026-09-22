#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
applications="$HOME/.local/share/applications"
if [[ -n "${XDG_DESKTOP_DIR:-}" ]]; then
  desktop_dir="$XDG_DESKTOP_DIR"
elif command -v xdg-user-dir >/dev/null 2>&1; then
  desktop_dir="$(xdg-user-dir DESKTOP)"
else
  desktop_dir="$HOME/Desktop"
fi
launcher_name="air-ground-perception-system.desktop"

mkdir -p "$applications" "$desktop_dir"

write_launcher() {
  local target="$1"
  printf '%s\n' \
    '[Desktop Entry]' \
    'Type=Application' \
    'Version=1.0' \
    'Name=空地感知联合调试系统' \
    'Comment=双相机、ARS548与激光雷达联合调试' \
    "Exec=$project_root/scripts/launch_gui.sh" \
    "Path=$project_root" \
    "Icon=$project_root/assets/icons/air-ground-perception-car.png" \
    'Terminal=false' \
    'Categories=Development;Engineering;' \
    'StartupNotify=true' > "$target"
  chmod +x "$target"
}

write_launcher "$applications/$launcher_name"
write_launcher "$desktop_dir/$launcher_name"

if command -v gio >/dev/null 2>&1; then
  gio set "$desktop_dir/$launcher_name" metadata::trusted true 2>/dev/null || true
fi

echo "Application launcher: $applications/$launcher_name"
echo "Desktop launcher: $desktop_dir/$launcher_name"
