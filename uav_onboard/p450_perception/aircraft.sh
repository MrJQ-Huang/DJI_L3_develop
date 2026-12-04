#!/usr/bin/env bash
set -e

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
export P450_WITH_LIO=1 P450_LIO_CONFIG="$here/calib/fastlio_mid360.yaml"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
export PYTHONPATH="$here/runtime:$here/../p450_sensor_view${PYTHONPATH:+:$PYTHONPATH}"
exec "$here/../p450_sensor_view/aircraft.sh" /usr/bin/python3 -u "$here/server.py"
