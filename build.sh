#!/usr/bin/env bash
# Build a catkin workspace and bundled libraries without a global install.
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"
unset PYTHONHOME
source /opt/ros/noetic/setup.bash
jobs="${JOBS:-4}"
mkdir -p .deps logs src/mimu/dataset runs/{simu,real}
ct="$PWD/src/mimu/thirdparty"
tv="$ct/ctraj/thirdparty"
options=()
if [[ -n "${Eigen3_DIR:-}" ]]; then
    options+=("-DEigen3_DIR=$Eigen3_DIR")
elif [[ -f /usr/local/share/eigen3/cmake/Eigen3Config.cmake ]]; then
    options+=(-DEigen3_DIR=/usr/local/share/eigen3/cmake)
fi
# Prefer the PCL build used by the distribution's ROS packages.
system_pcl="/usr/lib/$(gcc -print-multiarch)/cmake/pcl"
if [[ -z "${PCL_DIR:-}" && -f "$system_pcl/PCLConfig.cmake" ]]; then
    PCL_DIR="$system_pcl"
fi
if [[ -n "${PCL_DIR:-}" ]]; then options+=("-DPCL_DIR=$PCL_DIR"); fi
if [[ -n "${CERES_SOURCE:-}" ]]; then
    cmake -S "$CERES_SOURCE" -B .deps/ceres-build "${options[@]}" \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PWD/.deps/ceres" \
        -DBUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF -DBUILD_BENCHMARKS=OFF \
        -DBUILD_SHARED_LIBS=ON -DUSE_CUDA=OFF -DEXPORT_BUILD_DIR=OFF
    cmake --build .deps/ceres-build -j "$jobs"
    cmake --install .deps/ceres-build
fi
if [[ -z "${Ceres_DIR:-}" && -f .deps/ceres/lib/cmake/Ceres/CeresConfig.cmake ]]; then
    Ceres_DIR="$PWD/.deps/ceres/lib/cmake/Ceres"
fi
cmake -S "$tv/tiny-viewer" -B "$tv/tiny-viewer-build" "${options[@]}"
cmake --build "$tv/tiny-viewer-build" --target tiny-viewer -j "$jobs"
cmake --install "$tv/tiny-viewer-build" --prefix "$tv/tiny-viewer-install"
if [[ -n "${Ceres_DIR:-}" ]]; then options+=("-DCeres_DIR=$Ceres_DIR"); fi
cmake -S "$ct/ctraj" -B "$ct/ctraj-build" "${options[@]}"
cmake --build "$ct/ctraj-build" --target ctraj -j "$jobs"
cmake --install "$ct/ctraj-build" --prefix "$ct/ctraj-install"
catkin_make --force-cmake -j"$jobs" -DCMAKE_BUILD_TYPE=Release \
    -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCATKIN_ENABLE_TESTING=OFF "${options[@]}"
source devel/setup.bash
for bin in devel/lib/mimu/mimu_{prog,simu,replay}; do
    [[ -x "$bin" ]]
    deps="$(ldd "$bin")"
    if grep 'not found' <<< "$deps"; then exit 1; fi
done
echo "Build complete. Run bash run.sh simu to try an example."
