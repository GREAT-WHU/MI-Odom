#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"
export PATH="/usr/local/bin:/usr/bin:/bin:$PATH"
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export PYTHONPATH="$PWD/.deps/eval:$PWD/scripts:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec /usr/bin/python3 scripts/evaluate.py "$@"
