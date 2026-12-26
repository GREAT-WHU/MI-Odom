#!/usr/bin/env bash
# Ubuntu-20.04 / ROS Noetic. Exports stay in this process.
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"
if [[ ! -x devel/lib/mimu/mimu_prog || ! -x devel/lib/mimu/mimu_simu ]]; then
    echo "Run bash build.sh first" >&2
    exit 1
fi
export PATH="/usr/local/bin:/usr/bin:/bin:$PATH"
unset ROS_HOSTNAME ROS_NAMESPACE ROS_MASTER_URI PYTHONHOME
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export ROS_IP=127.0.0.1 ROS_HOME="$PWD/.ros"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p "$ROS_HOME" logs
exec /usr/bin/python3 scripts/run_local.py "$@"
