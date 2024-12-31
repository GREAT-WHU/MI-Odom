#include "core/data_manager.h"

namespace ns_mimu {
    // -------------------
    // static member field
    // -------------------
    std::mutex DataManager::IMUDataSeqMutex = {};

    DataManager::DataManager(const ros::NodeHandlePtr &handler, const ns_mimu::Configor::Ptr &configor)
            : handler(handler), configor(configor), MIMU_TIME_EPOCH(std::optional<double>()) {
        spdlog::info("'DataManager' has been booted, thread id: {}.", MIMU_TO_STR(std::this_thread::get_id()));
        // -------------------------------------------------------
        // create imu message subscriber based on the message type
        // -------------------------------------------------------
        
        refIMUTopic = configor->dataStream.ReferIMU;
        for (const auto& pair : configor->dataStream.IMUTopics) {
            std::string curTopic = pair.first;
            IMUMsgType curMsgType = EnumCast::stringToEnum<IMUMsgType>(pair.second.Type);

            ros::Subscriber curSuber;
            switch (curMsgType) {
                case IMUMsgType::SENSOR_IMU:
                    curSuber = handler->subscribe<sensor_msgs::Imu>(curTopic, configor->preference.IMUMsgQueueSize
                    , boost::bind(&DataManager::HandleIMUMessage, this, _1, curTopic));
                break;
  
            }

            imuSubsers.insert(std::make_pair(curTopic, curSuber));
            imuDataSeqs[curTopic];
        }
    }

    DataManager::Ptr DataManager::Create(const ros::NodeHandlePtr &handler, const Configor::Ptr &configor) {
        return std::make_shared<DataManager>(handler, configor);
    }

    std::pair<std::list<IMUFrame::Ptr>::iterator, std::list<IMUFrame::Ptr>::iterator> DataManager::ExtractIMUDataPiece(double start, double end, std::string topic) {
        LOCK_IMU_DATA_SEQ
        std::list<IMUFrame::Ptr> dataSeq;
        auto sIter = std::find_if(imuDataSeqs[topic].rbegin(), imuDataSeqs[topic].rend(), [start](const IMUFrame::Ptr &frame) {
            return frame->GetTimestamp() < start;
        }).base();
        auto eIter = std::find_if(imuDataSeqs[topic].rbegin(), imuDataSeqs[topic].rend(), [end](const IMUFrame::Ptr &frame) {
            return frame->GetTimestamp() < end;
        }).base();
        return std::pair(sIter, eIter);
    }

    std::list<IMUFrame::Ptr> DataManager::ExtractIMUDataPieceSafely(double start, double end, std::string topic) {
        LOCK_IMU_DATA_SEQ
        std::list<IMUFrame::Ptr> dataSeq;
        auto sIter = std::find_if(imuDataSeqs[topic].rbegin(), imuDataSeqs[topic].rend(), [start](const IMUFrame::Ptr &frame) {
            return frame->GetTimestamp() < start;
        }).base();
        auto eIter = std::find_if(imuDataSeqs[topic].rbegin(), imuDataSeqs[topic].rend(), [end](const IMUFrame::Ptr &frame) {
            return frame->GetTimestamp() < end;
        }).base();
        std::copy(sIter, eIter, std::back_inserter(dataSeq));
        return dataSeq;
    }

    std::list<IMUFrame::Ptr> DataManager::ExtractIMUDataPieceSafely(double start, std::string topic) {
        LOCK_IMU_DATA_SEQ
        std::list<IMUFrame::Ptr> dataSeq;
        auto sIter = std::find_if(imuDataSeqs[topic].rbegin(), imuDataSeqs[topic].rend(), [start](const IMUFrame::Ptr &frame) {
            return frame->GetTimestamp() < start;
        }).base();
        std::copy(sIter, imuDataSeqs[topic].end(), std::back_inserter(dataSeq));
        return dataSeq;
    }

    double DataManager::GetIMUSeqEndTimeSafely() const {
        std::vector<double> vec;
        
        LOCK_IMU_DATA_SEQ
        for (auto seq : imuDataSeqs) {
            vec.push_back(seq.second.back()->GetTimestamp());
        }
        auto max_it = std::max_element(vec.begin(), vec.end());
        
        return *max_it;
    }

    const std::optional<double> &DataManager::GetMIMUTimeEpoch() const {
        return MIMU_TIME_EPOCH;
    }

    double DataManager::GetIMUStartTimeSafely(std::string topic) {
        LOCK_IMU_DATA_SEQ
        return imuDataSeqs[topic].front()->GetTimestamp();
    }

    double DataManager::GetIMUEndTimeSafely(std::string topic) {
        LOCK_IMU_DATA_SEQ
        return imuDataSeqs[topic].back()->GetTimestamp();
    }

    std::pair<Eigen::Vector3d, Eigen::Matrix3d> DataManager::AcceMeanVar(const std::list<IMUFrame::Ptr> &data) {
        if (data.empty()) { return {Eigen::Vector3d::Zero(), Eigen::Matrix3d::Zero()}; }

        Eigen::MatrixXd matrix(data.size(), 3);
        int i = 0;
        for (const auto &v: data) { matrix.row(i++) = v->GetAcce(); }

        Eigen::Vector3d mean = matrix.colwise().mean();
        Eigen::Matrix3d var = ((matrix.rowwise() - matrix.colwise().mean()).transpose() *
                               (matrix.rowwise() - matrix.colwise().mean())) / static_cast<double>(data.size() - 1);

        return {mean, var};
    }

    std::pair<Eigen::Vector3d, Eigen::Matrix3d> DataManager::GyroMeanVar(const std::list<IMUFrame::Ptr> &data) {
        if (data.empty()) { return {Eigen::Vector3d::Zero(), Eigen::Matrix3d::Zero()}; }

        Eigen::MatrixXd matrix(data.size(), 3);
        int i = 0;
        for (const auto &v: data) { matrix.row(i++) = v->GetGyro(); }

        Eigen::Vector3d mean = matrix.colwise().mean();
        Eigen::Matrix3d var = ((matrix.rowwise() - matrix.colwise().mean()).transpose() *
                               (matrix.rowwise() - matrix.colwise().mean())) / static_cast<double>(data.size() - 1);

        return {mean, var};
    }

    void DataManager::EraseOldDataPieceSafely(double time) {
        {
            LOCK_IMU_DATA_SEQ
            for (auto config : configor->dataStream.IMUTopics) {
                auto topic = config.first;
                auto iter = std::find_if(imuDataSeqs.at(topic).rbegin(), imuDataSeqs.at(topic).rend(), [time](const IMUFrame::Ptr &frame) {
                    return frame->GetTimestamp() < time;
                }).base();
                imuDataSeqs.at(topic).erase(imuDataSeqs.at(topic).begin(), iter);
            }
        }
    }

    const std::list<IMUFrame::Ptr> &DataManager::GetIMUDataSeq(std::string topic) const {
        auto it = imuDataSeqs.find(topic);
        if (it != imuDataSeqs.end()) {
        return it->second;
        }
    }

}

