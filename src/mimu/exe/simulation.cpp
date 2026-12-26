#include "ros/ros.h"
#include "thread"
#include "core/status.h"
#include "core/mimu.h"
#include "view/view_util.h"
#include "tiny-viewer/core/multi_viewer.h"
#include "nofree/simulation.hpp"
#include "cereal/types/utility.hpp"

// config the 'spdlog' log pattern
void ConfigSpdlog() {
    // [log type]-[thread]-[time] message
    spdlog::set_pattern("%^[%L]%$-[%t]-[%H:%M:%S.%e] %v");

    // set log level
    spdlog::set_level(spdlog::level::debug);
}

template<class Type>
Type GetParamFromROS(const std::string &param) {
    Type par;
    if (!ros::param::get(param, par)) {
        throw ns_mimu::Status(
                ns_mimu::Status::Flag::CRITICAL,
                fmt::format("the ros param couldn't obtained from '{}'.", param)
        );
    }
    return par;
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "mimu_simu_node");
    try {
        ConfigSpdlog();

        auto outputPath = GetParamFromROS<std::string>("/mimu_simu_node/output_path");
        spdlog::info("config output path: '{}'", outputPath);

        auto imuNum = GetParamFromROS<int>("/mimu_simu_node/imu_num");
        spdlog::info("imu number: '{}'", imuNum);

        auto frequency = GetParamFromROS<int>("/mimu_simu_node/frequency");
        spdlog::info("frequency: '{}'", frequency);

        auto noise = GetParamFromROS<std::string>("/mimu_simu_node/noise");
        auto n = ns_mimu::SplitString(noise, ';');
        if (n.size() != 2) {
            throw ns_mimu::Status(
                    ns_mimu::Status::Flag::CRITICAL,
                    "wrong noises are set, they are should be [acce;gyro]."
            );
        }
        double acceNoise = std::stod(n[0]), gyroNoise = std::stod(n[1]);
        spdlog::info("accelerator noise: '{}'", acceNoise);
        spdlog::info("gyroscope noise: '{}'", gyroNoise);

        auto bias = GetParamFromROS<std::string>("/mimu_simu_node/bias");
        auto b = ns_mimu::SplitString(bias, ';');
        if (b.size() != 2) {
            throw ns_mimu::Status(
                    ns_mimu::Status::Flag::CRITICAL,
                    "wrong biases are set, they are should be [acce;gyro]."
            );
        }
        double acceBias = std::stod(b[0]), gyroBias = std::stod(b[1]);
        spdlog::info("accelerator bias: '{}'", acceBias);
        spdlog::info("gyroscope bias: '{}'", gyroBias);

        ns_mimu::MultiSensorSimulator(outputPath).Simulate(
                imuNum, acceNoise, gyroNoise, acceBias, gyroBias, frequency
        );
        

    } catch (const ns_mimu::Status &status) {
        // if error happened, print it
        switch (status.flag) {
            case ns_mimu::Status::Flag::FINE:
                // this case usually won't happen
                spdlog::info(status.what);
                break;
            case ns_mimu::Status::Flag::WARNING:
                spdlog::warn(status.what);
                break;
            case ns_mimu::Status::Flag::ERROR:
                spdlog::error(status.what);
                break;
            case ns_mimu::Status::Flag::CRITICAL:
                spdlog::critical(status.what);
                break;
        }
    } catch (const std::exception &e) {
        // an unknown exception not thrown by this program
        spdlog::critical(e.what());
    }
    ros::shutdown();
    return 0;
}