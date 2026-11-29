#!/usr/bin/env bash
# Restore only the caller's video/render groups, then drop all capabilities.
# No restart, group database or device edits in the already running container.
set -euo pipefail
project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
container_name=agps-perception-ui
[[ $# -gt 0 ]] || { echo '用法: exec_gui_user.sh COMMAND [ARG...]' >&2; exit 2; }
uid="$(id -u)"
gid="$(id -g)"
[[ "$uid" != 0 ]] || { echo '请以桌面普通用户运行 GUI。' >&2; exit 1; }
mounted="$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/workspace"}}{{.Source}}{{end}}{{end}}' "$container_name")"
[[ "$mounted" == "$project_root" ]] || { echo '拒绝操作挂载其他工作区的容器。' >&2; exit 1; }
caller_groups=" $(id -G) "
gpu_groups=()
for group_name in video render; do
  entry="$(getent group "$group_name" || true)"
  [[ -n "$entry" ]] || continue
  IFS=: read -r _ _ group_id _ <<< "$entry"
  if [[ "$group_id" =~ ^[0-9]+$ && "$caller_groups" == *" $group_id "* ]]; then
    gpu_groups+=("$group_id")
  fi
done
group_args=(--clear-groups)
if ((${#gpu_groups[@]})); then
  group_args=("--groups=$(IFS=,; echo "${gpu_groups[*]}")")
fi
air_ground_env=()
if [[ -n "${AIR_GROUND_SSH_KEY:-}" ]]; then
  air_ground_env+=(-e "AIR_GROUND_SSH_KEY=$AIR_GROUND_SSH_KEY")
fi
if [[ -n "${AIR_GROUND_KNOWN_HOSTS:-}" ]]; then
  air_ground_env+=(-e "AIR_GROUND_KNOWN_HOSTS=$AIR_GROUND_KNOWN_HOSTS")
fi

# Docker exec --user UID:GID discards supplementary groups. Only setpriv runs
# as container root; the command, ROS setup and Python all run after dropping UID.
exec docker exec --user 0 "${air_ground_env[@]}" \
  -e XDG_CONFIG_HOME=/workspace/data/perception/gui-config \
  -e XDG_CACHE_HOME=/workspace/data/perception/gui-cache \
  -e DISPLAY="${DISPLAY:-}" -e XAUTHORITY=/tmp/agps-perception.xauthority \
  -e PERCEPTION_RUNTIME="${PERCEPTION_GUI_RUNTIME:-/workspace/data/perception/runtime}" \
  -w /workspace "$container_name" \
  /usr/bin/setpriv "--reuid=$uid" "--regid=$gid" "${group_args[@]}" \
  --no-new-privs --inh-caps=-all --ambient-caps=-all --bounding-set=-all "$@"
