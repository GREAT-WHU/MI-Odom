#include "sensor/imu_data_loader.h"
#include "util/enum_cast.hpp"
#include "core/status.h"
#include "spdlog/fmt/fmt.h"

namespace ns_mimu {


    IMUDataUnpacker::Ptr IMUDataUnpacker::Create() {
        return std::make_shared<IMUDataUnpacker>();
    }

    IMUFrame::Ptr IMUDataUnpacker::Unpack(const sensor_msgs::Imu::ConstPtr &msg) {

        auto acce = Eigen::Vector3d(
                msg->linear_acceleration.x,
                msg->linear_acceleration.y,
                msg->linear_acceleration.z
        );
        auto gyro = Eigen::Vector3d(
                msg->angular_velocity.x,
                msg->angular_velocity.y,
                msg->angular_velocity.z
        );

        return IMUFrame::Create(msg->header.stamp.toSec(), gyro, acce);
    }
}