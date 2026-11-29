#!/usr/bin/env bash
# Annotation CPU planning and the existing isolated BEVFusion GPU container only.
set -euo pipefail
adapt_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$adapt_root"
if [[ $# -eq 0 ]]; then set -- plan; fi
case "${1:-plan}" in
  plan) exec "$adapt_root/.venv-annotation3d/bin/python" -I "$adapt_root/scripts/bevfusion/adapt_hard_negatives.py" "$@" ;;
  diagnostic|fit) exec docker exec agps-bevfusion python scripts/bevfusion/adapt_hard_negatives.py "$@" ;;
  *) echo 'Usage: bash scripts/bevfusion/adapt.sh plan | diagnostic --run NAME | fit --run NAME' >&2;exit 2 ;;
esac
