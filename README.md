# MI-Odom

## A Real-Time Attitude Estimation Method for Multiple IMUs with Online Spatiotemporal Calibration

## News

This code repository is open source at 1/1, 2025.



# Code Description

The whole project is a ROS (only tested on Ubuntu 20.04 noetic) workspace. 



## System Overview

<div align=center><img src="./Fig/system.png" width =90%></div>

This method is a continuous-time-based real-time attitude estimation method using only multiple IMUs. Meanwhile, a coarse-to-fine spatiotemporal calibration method is also proposed to improve the feasibility of the proposed method without using any prior knowledge.



# Boot MI-Odom

1. Prerequisites

   + install **ROS** (for Ubuntu 20.04):

     ```bash
     sudo apt install ros-noetic-desktop-full
     echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
     source ~/.bashrc
     ```

   + install **Ceres**:
   
     ```bash
     see the GitHub Profile of Ceres library, clone it, compile it, and install it. Make sure that the version of Ceres contains the Manifold module. (Ceres version equal to 2.2.0 or higher than that)
     ```
   
   - install `Sophus`:
   
     see the `GitHub` Profile of **[Sophus](https://github.com/strasdat/Sophus.git)** library, clone it, compile it, and install it. **Set option`SOPHUS_USE_BASIC_LOGGING` `ON` when compile (`cmake`) the Sophus library, this would avoid to involve `fmt` logger dependency (as the following `spdlog` would use internal `fmt` too, which may lead to conflict).**
   
   - install `magic-enum`:
   
     see the `GitHub` Profile of **[magic-enum](https://github.com/Neargye/magic_enum.git)** library, clone it, compile it, and install it.
   
   - install `Pangolin`:
   
     see the `GitHub` Profile of **[Pangolin](https://github.com/stevenlovegrove/Pangolin.git)** library, clone it, compile it, and install it.
   
   - install `spdlog`:
   
     see the `GitHub` Profile of **[spdlog](https://github.com/gabime/spdlog.git)** library, clone it, compile it, and install it. **Though this library can be installed by `sudo apt-get install libspdlog-dev`, the version is too old to support `river`, thus installing from the source is recommended.**
   
   - install `cereal`, `yaml-cpp`:
   
     ```
     sudo apt-get install libcereal-dev
     sudo apt-get install libyaml-cpp-dev
     ```

2. Compile

   + clone the source code and change directory to '`mimu`', and run '`build_thirdparty.sh`'.

     ```bash
     cd mimu
     chmod +x build_thirdparty.sh
     ./build_thirdparty.sh
     ```

   + change directory to the ros workspace and clone/build '`serial`' as thirdparty :

     ```
     cd ..
     git clone https://github.com/wjwwood/serial.git
     catkin_make -DCATKIN_WHITELIST_PACKAGES="serial"
     ```
   
   + compile `mimu`
   
     ```
     catkin_make -DCATKIN_WHITELIST_PACKAGES="mimu"
     ```
   
   

# Launch MI-Odom

1. Simulation Test

   We have already deployed a a program for generating simulation data. Just go to `mimu/launch` folder and perform some modifies to `mimu-simu.launch` file if needed. Then we launch:

   ```
   roslaunch mimu mimu-simu.launch
   ```

   Here is the example of simulated IMUs that are randomly disturbed and motion trajectories.

   <div align=center><img src="./Fig/sim_imu.png" width =90%></div>

   this would also generate a simulated rosbag and some related ground-truth files:

   - `simu_imu.bag`: the simulated rosbag which contains IMU message topics:

   - ```
     path:        simu_imus.bag
     version:     2.0
     duration:    58.0s
     start:       Jan 01 1970 08:00:01.00 (1.00)
     end:         Jan 01 1970 08:00:58.99 (58.99)
     size:        82.6 MB
     messages:    232010
     compression: none [107/107 chunks]
     types:       sensor_msgs/Imu [6a62c6daae103f4ff57a132d6f95cec2]
     topics:      /imu0/frame   23201 msgs    : sensor_msgs/Imu
                  /imu1/frame   23201 msgs    : sensor_msgs/Imu
                  /imu2/frame   23201 msgs    : sensor_msgs/Imu
                  /imu3/frame   23201 msgs    : sensor_msgs/Imu
                  /imu4/frame   23201 msgs    : sensor_msgs/Imu
                  /imu5/frame   23201 msgs    : sensor_msgs/Imu
                  /imu6/frame   23201 msgs    : sensor_msgs/Imu
                  /imu7/frame   23201 msgs    : sensor_msgs/Imu
                  /imu8/frame   23201 msgs    : sensor_msgs/Imu
                  /imu9/frame   23201 msgs    : sensor_msgs/Imu
     ```

     

   - `trajectory.json`: the simulated rotation and transaction b-splines.

   - `truth_align_to_imu0.yaml`: the ground truth of spatiotemporal parameters between simulated IMUs.

   The next steps are simple, just modify the file paths of the ros bag in the configuration file `config-simu.yaml` in `mimu/config/`, and then configure the launch file of `mimu`, i.e., `mimu-prog-simu.launch`. Then, we launch '`mimu`':

   ```
   roslaunch mimu mimu-prog-simu.launch
   ```

2. Real-World Test

   The data of the real-world experiments were collected by  **[LI-Calib](https://arxiv.org/pdf/2007.14759)**  and available at **[here](https://drive.google.com/drive/folders/1kYLVLMlwchBsjAoNqnrwq2N2Ow5na4VD)**, which consists of a mechanical LiDAR (VLP-16) and three MEMS-IMUs (MTi-100 series). The bag info of `Court-01.bag` is detailed as:

   ```
   path:        Court-01.bag
   version:     2.0
   duration:    31.8s
   start:       Feb 10 2020 14:55:57.33 (1581317757.33)
   end:         Feb 10 2020 14:56:29.15 (1581317789.15)
   size:        54.5 MB
   messages:    76658
   compression: none [70/70 chunks]
   types:       sensor_msgs/Imu            [6a62c6daae103f4ff57a132d6f95cec2]
                velodyne_msgs/VelodyneScan [50804fc9533a0e579e6322c04ae70566]
   topics:      /imu1/data          12726 msgs    : sensor_msgs/Imu
                /imu1/data_sync     12725 msgs    : sensor_msgs/Imu
                /imu2/data          12725 msgs    : sensor_msgs/Imu
                /imu2/data_sync     12725 msgs    : sensor_msgs/Imu
                /imu3/data          12724 msgs    : sensor_msgs/Imu
                /imu3/data_sync     12724 msgs    : sensor_msgs/Imu
                /velodyne_packets     309 msgs    : velodyne_msgs/VelodyneScan
   ```

   Take Court-01.bag as an example, we can launch `mimu` with proper modification on `mimu-prog-real.launch`.

   ```
   roslaunch mimu mimu-prog-real.launch
   ```

