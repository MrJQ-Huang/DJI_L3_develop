#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if command -v xdg-user-dir >/dev/null 2>&1; then
  desktop_dir="$(xdg-user-dir DESKTOP)"
else
  desktop_dir="$HOME/Desktop"
fi
target="$desktop_dir/cam1_AT128P一键采集.sh"

mkdir -p "$desktop_dir"
cat > "$target" <<EOF
#!/usr/bin/env bash
exec bash "$project_root/tools/cam1_at128p/preview_lidar_pair.sh" "\$@"
EOF
chmod +x "$target"
echo "Installed: $target"
