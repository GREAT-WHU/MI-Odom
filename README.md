# MI-Odom

**Real-Time Attitude Estimation of Multiple IMUs With Online Spatiotemporal Calibration**

MI-Odom estimates body orientation from multiple inertial measurement units (IMUs). It represents rotation with a continuous-time spline and estimates the relative orientations and clock offsets of the sensors online. The workspace includes a ROS node, an IMU simulator and a bag replay tool for distance-based evaluation.

![MI-Odom system overview](Fig/system.png)

## Build

The target platform is Ubuntu 20.04 with ROS Noetic, catkin, a C++17 compiler and CMake 3.16 or later.

| Dependency | Configuration |
| --- | --- |
| Eigen and Ceres Solver | Eigen 3.4 and Ceres 2.2.0 with matching Eigen headers |
| PCL and ROS | PCL 1.10, `pcl_ros`, `pcl_conversions`, `rosbag`, `roslaunch`, `sensor_msgs` and `geometry_msgs` |
| [Sophus](https://github.com/strasdat/Sophus) | Build with `SOPHUS_USE_BASIC_LOGGING=ON` |
| Other C++ packages | [Pangolin](https://github.com/stevenlovegrove/Pangolin), [magic_enum](https://github.com/Neargye/magic_enum), [spdlog](https://github.com/gabime/spdlog), cereal and yaml-cpp |
| Included libraries | The build script compiles tiny-viewer and ctraj from `src/mimu/thirdparty` |

Run the following commands at the root of the checkout after installing the dependencies.

```bash
bash build.sh
/usr/bin/python3 -m pip install --target .deps/eval -r requirements.txt
```

The scripts source the ROS and catkin environments. Python packages for evaluation are installed inside the workspace. For a custom Ceres installation, set `Ceres_DIR` to the directory containing `CeresConfig.cmake`. Alternatively, set `CERES_SOURCE` to a Ceres source tree to build a local copy.

```bash
JOBS=4 CERES_SOURCE=/path/to/ceres-solver-2.2.0 bash build.sh
```

The optional variables `Eigen3_DIR` and `PCL_DIR` select the matching CMake package directories.

## Simulation

```bash
bash run.sh generate
bash run.sh simu
bash evaluate.sh simu --imus 3
```

The default generator produces ten IMU streams at 400 Hz. To change the number of sensors, sampling frequency, noise or bias, edit [mimu-simu.launch](src/mimu/launch/mimu-simu.launch). Use `bash run.sh generate --visualize` with an OpenGL display to inspect the sensor layout and motion.

![Simulated IMU setup](Fig/sim_imu.png)

Each simulation produces `simu_imus.bag`, `trajectory.json` and `truth_align_to_imu0.yaml`. The latest dataset path is recorded in `src/mimu/dataset/latest.txt`. Compare different sensor counts on the same generated motion.

```bash
for n in 1 2 3 4 5 9; do
    bash evaluate.sh simu --imus "$n"
done
```

Pass `--dataset /path/to/simulation` to evaluate a particular simulation.

## Recorded data

The [LI-Calib dataset](https://drive.google.com/drive/folders/1kYLVLMlwchBsjAoNqnrwq2N2Ow5na4VD) provides Court sequences recorded with a VLP-16 lidar and three MTi-100 IMUs. The default [real-data configuration](src/mimu/config/config-real.yaml) reads `/imu1/data_sync`, `/imu2/data_sync` and `/imu3/data_sync`, using IMU1 as the reference.

Place the bags in `data/` or point `MI_ODOM_DATA` to the dataset directory. The ROS launcher starts a local master and saves results after playback.

```bash
export MI_ODOM_DATA=/path/to/bags
bash run.sh real --court 2
bash run.sh real --court 2 --imus 2 --rate 0.5
```

For a different file name, use `--bag /path/to/recording.bag`. To use calibrated gyroscope biases, supply one file per IMU in `private/bias/`, named `court-imu1-bias.yaml`, `court-imu2-bias.yaml` and `court-imu3-bias.yaml`. Follow the `Intrinsics.GYRO.BIAS` layout in [imu-intri.yaml](src/mimu/config/imu-intri.yaml). Values are in rad/s. Enable these files with `--bias-prior` and optionally select a directory with `--bias-dir`.

## Distance-based relative rotation error

The evaluation tool runs the estimator using bag timestamps or reads an existing `mimu_output` directory. A recorded sequence requires a reference trajectory in the IMU1 frame with the same timestamps and units as the bag. Supply one TUM pose per line in ascending time order, with time in seconds and position in metres.

```text
timestamp x y z qx qy qz qw
```

```bash
bash evaluate.sh real --court 2 --reference /path/to/Court-02.tum

# Score the most recent ROS playback of Court-02.
bash evaluate.sh real --court 2 --reference /path/to/Court-02.tum \
    --run "$(cat runs/real/latest.txt)"
```

For each start pose, the evaluator locates the endpoint at the requested distance along the reference trajectory. It interpolates orientations with SLERP and measures the angle between the reference and estimated relative rotations. Simulation uses 10, 20, 30, 40 and 50 m. Recorded data uses 10% to 50% of the full reference path in 10% increments. Only pairs inside the shared time interval contribute.

The evaluator reports pair counts, quartiles, RMSE and the 95th percentile in degrees. The separate attitude RMSE aligns the first overlapping frame.

| Output | Contents |
| --- | --- |
| `runs/<mode>/<timestamp>/` | ROS playback logs, configuration and results |
| `evaluation/<mode>/<timestamp>/` | Timestamp-driven replay and metrics |
| `mimu_output/` | Orientation samples, spline parameters and calibration |
| `distance_metrics.json` | Per-distance statistics next to `mimu_output/` |

## License

MI-Odom is distributed under the [MIT License](LICENSE). The included libraries retain their original license files.
