#ifndef MIMU_IMU_DATA_LOADER_H
#define MIMU_IMU_DATA_LOADER_H

#include "sensor_msgs/Imu.h"
#include "rosbag/message_instance.h"
#include "sensor/imu.h"

namespace ns_mimu {
    enum class IMUMsgType {
        SENSOR_IMU
    };

    class IMUDataUnpacker {
    public:
        using Ptr = std::shared_ptr<IMUDataUnpacker>;

    public:
        explicit IMUDataUnpacker() = default;

        static IMUDataUnpacker::Ptr Create();

        static IMUFrame::Ptr Unpack(const sensor_msgs::Imu::ConstPtr &msg);
    };

}

#endif //MIMU_IMU_DATA_LOADER_H
