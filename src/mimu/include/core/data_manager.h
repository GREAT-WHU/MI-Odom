#ifndef MIMU_DATA_MANAGER_H
#define MIMU_DATA_MANAGER_H

#include "config/configor.h"
#include "sensor/imu_data_loader.h"
#include "ros/ros.h"
#include "sensor_msgs/Imu.h"
#include "core/status.h"
// #include "boost/bind.hpp"

namespace ns_mimu {
    // unique locks for mutexes
#define LOCK_IMU_DATA_SEQ std::unique_lock<std::mutex> imuDataLock(DataManager::IMUDataSeqMutex);

    class DataManager {
    public:
        using Ptr = std::shared_ptr<DataManager>;

    private:
        // ros node handler used for creating subscribers, i.e., 'imuSuber' and 'radarSuber'
        ros::NodeHandlePtr handler;
        Configor::Ptr configor;

        std::optional<double> MIMU_TIME_EPOCH;

        std::string refIMUTopic;
        std::map<std::string, ros::Subscriber> imuSubsers;
        std::map<std::string, std::list<IMUFrame::Ptr>> imuDataSeqs;

    public:
        // mutexes employed in multi-thread framework
        static std::mutex IMUDataSeqMutex;

    public:
        explicit DataManager(const ros::NodeHandlePtr &handler, const Configor::Ptr &configor);

        static Ptr Create(const ros::NodeHandlePtr &handler, const Configor::Ptr &configor);

        [[nodiscard]] const std::optional<double> &GetMIMUTimeEpoch() const;

        [[nodiscard]] double GetIMUSeqEndTimeSafely() const;

        double GetIMUStartTimeSafely(std::string string);

        double GetIMUEndTimeSafely(std::string string);

        const std::list<IMUFrame::Ptr> &GetIMUDataSeq(std::string topic) const;

        std::list<IMUFrame::Ptr> ExtractIMUDataPieceSafely(double start, double end, std::string topic);

        std::pair<std::list<IMUFrame::Ptr>::iterator, std::list<IMUFrame::Ptr>::iterator> ExtractIMUDataPiece(double start, double end, std::string topic);

        std::list<IMUFrame::Ptr> ExtractIMUDataPieceSafely(double start, std::string topic);

        static std::pair<Eigen::Vector3d, Eigen::Matrix3d> AcceMeanVar(const std::list<IMUFrame::Ptr> &data);

        static std::pair<Eigen::Vector3d, Eigen::Matrix3d> GyroMeanVar(const std::list<IMUFrame::Ptr> &data);

        void EraseOldDataPieceSafely(double time);

    protected:
        void HandleIMUMessage(const sensor_msgs::Imu::ConstPtr&msg, const std::string& topic) {

            auto frame = IMUDataUnpacker::Unpack(msg);
            // try to initialize the time epoch of MIMU
            if (MIMU_TIME_EPOCH == std::nullopt) {
                MIMU_TIME_EPOCH = frame->GetTimestamp();
                spdlog::info("time epoch of MI-Odom initialized by imu frame: {:.6f}", *MIMU_TIME_EPOCH);
            }
            // set fra e
            // Keep acquisition time immutable. IMUGyroFactor applies the current offset once.
            frame->SetTimestamp(frame->GetTimestamp() - *MIMU_TIME_EPOCH);
            {                
                LOCK_IMU_DATA_SEQ
                imuDataSeqs[topic].push_back(frame);
            }

            auto status = MIMUStatus::GetStatusPackSafely();
            if (!MIMUStatus::IsWith(MIMUStatus::StateManager::Status::HasInitialized, status.StateMagr)) {
                if (frame->GetTimestamp() >= 5.0 && GetIMUSeqEndTimeSafely() >= 5.0) {
                    LOCK_MIMU_STATUS

                    MIMUStatus::DataManager::CurStatus = MIMUStatus::DataManager::Status::IMUArrayForInitIsReady;
                }
            }
        }
    };

}

#endif //MIMU_DATA_MANAGER_H
