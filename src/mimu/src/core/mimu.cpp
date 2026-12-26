

#include "core/mimu.h"
#include "cereal/types/utility.hpp"

namespace ns_mimu {

    MIMU::MIMU(const Configor::Ptr &configor)
            : handler(new ros::NodeHandle), configor(configor),
              dataMagr(DataManager::Create(handler, configor)),
              stateMagr(StateManager::Create(dataMagr, configor)),
              stateMagrThread(std::make_shared<std::thread>(&StateManager::Run, stateMagr)) 
              {
        /**
         * 1. Once the 'dataMagr' is created, the ros::Subscriber start waiting receive ros message from multiple imus;
         * 2. The 'StateManager::Run' runs on another thread once 'stateMagrThread' is created;
         */
    }

    MIMU::Ptr MIMU::Create(const Configor::Ptr &configor) {
        return std::make_shared<MIMU>(configor);
    }

    void MIMU::Run() {
        spdlog::info("'MIMU::Run' has been booted, thread id: {}.", MIMU_TO_STR(std::this_thread::get_id()));

        // auto lastTimeShowDataStatus = ros::Time::now().toSec();
        ros::Rate rate(configor->preference.IncrementalOptRate);

        while (ros::ok()) {
            auto status = MIMUStatus::GetStatusPackSafely();

            if (MIMUStatus::IsWith(MIMUStatus::StateManager::Status::ShouldQuit, status.StateMagr)) {
                spdlog::warn("'MIMU::Run' quits normally.");
                break;
            }

            // -------------------
            // publish MIMU state
            // -------------------
            // PublishMIMUState(status);

            // --------------
            // erase old data
            // --------------
            // if (MIMUStatus::IsWith(MIMUStatus::StateManager::Status::HasInitialized, status.StateMagr)) {
            //     // if you want to evaluate the consistency by comparing inertial quantities, comment out this
            //     dataMagr->EraseOldDataPieceSafely(status.ValidStateEndTime);
            // }

            rate.sleep();
            ros::spinOnce();
        }
        stateMagrThread->join();
    }

    void MIMU::Save() {
        const auto status = MIMUStatus::GetStatusPackSafely();
        if (!MIMUStatus::IsWith(MIMUStatus::StateManager::Status::HasInitialized, status.StateMagr)) {
            spdlog::warn("No initialized trajectory to save.");
            return;
        }
        // Preserve earlier runs, including when launched directly via roslaunch.
        const std::string base = configor->dataStream.OutputPath + "/mimu_output";
        std::string tarDir = base;
        for (unsigned int i = 1; std::filesystem::exists(tarDir); ++i) {
            tarDir = base + "_" + std::to_string(i);
        }
        std::filesystem::create_directories(tarDir);

        // splines
        auto &splines = this->stateMagr->GetSplines();
        auto &so3Spline = splines->GetSo3Spline(Configor::Preference::SO3Spline);
        const double epoch = configor->preference.OutputResultsWithTimeAligned ? 0.0 : *dataMagr->GetMIMUTimeEpoch();
        const double so3ST = so3Spline.MinTime(), so3ET = so3Spline.MaxTime();

        so3Spline.SetStartTime(so3ST + epoch);

        splines->Save(tarDir + "/splines.json");
        stateMagr->RefineLeverArms(status.ValidStateEndTime);
        configor->dataStream.CalibParam.Save(tarDir + "/calibration.yaml", CerealArchiveType::Enum::YAML);

        so3Spline.SetStartTime(so3ST);

        // velocity
        const double st = so3ST, et = so3ET;

        std::vector<std::pair<double, Sophus::SO3d>> quatBtoW;
        for (double t = st + 2.0; t < et - 2.0;) {
            auto SO3_CurToW = so3Spline.Evaluate(t);
            quatBtoW.emplace_back(t + epoch, SO3_CurToW);

            t += 0.01;
        }

        // rotation
        {
            std::ofstream file(tarDir + "/rotation.json", std::ios::out);
            cereal::JSONOutputArchive ar(file);
            ar(cereal::make_nvp("quat_body_to_world", quatBtoW));
        }

        spdlog::info("outputs of 'MIMU' have been saved to dir '{}'.", tarDir);
    }

    // void MIMU::PublishMIMUState(const MIMUStatus::StatusPack &status) {
    //     if (!MIMUStatus::IsWith(MIMUStatus::StateManager::Status::NewStateNeedToPublish, status.StateMagr)) {
    //         return;
    //     }

    //     std::optional<StateManager::StatePack> state = this->stateMagr->GetStatePackSafely(
    //             status.ValidStateEndTime - Configor::Preference::StatePublishDelay
    //     );
    //     if (state == std::nullopt) { return; }

    //     MIMU::MIMUState mimuState;
    //     mimuState.header.stamp = ros::Time(state->timestamp);
    //     mimuState.header.frame_id = "world";

    //     mimuState.quaternion.x = state->SO3_CurToRef.unit_quaternion().x();
    //     mimuState.quaternion.y = state->SO3_CurToRef.unit_quaternion().y();
    //     mimuState.quaternion.z = state->SO3_CurToRef.unit_quaternion().z();
    //     mimuState.quaternion.w = state->SO3_CurToRef.unit_quaternion().w();

    //     statePublisher.publish(mimuState);

    //     {
    //         LOCK_MIMU_STATUS
    //         MIMUStatus::StateManager::CurStatus ^= MIMUStatus::StateManager::Status::NewStateNeedToPublish;
    //     }
    // }
}