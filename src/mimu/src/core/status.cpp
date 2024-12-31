#include "core/status.h"

namespace ns_mimu {
    // ------------------------
    // static initialized filed
    // ------------------------
    std::mutex MIMUStatus::StatusMutex = {};

    MIMUStatus::StateManager::Status MIMUStatus::StateManager::CurStatus = MIMUStatus::StateManager::Status::NONE;
    double MIMUStatus::StateManager::ValidStateEndTime = -1.0;

    MIMUStatus::DataManager::Status MIMUStatus::DataManager::CurStatus = MIMUStatus::DataManager::Status::NONE;

    MIMUStatus::StatusPack::StatusPack(MIMUStatus::StateManager::Status stateMagr, double ValidStateEndTime,
                                        MIMUStatus::DataManager::Status dataMagr)
            : StateMagr(stateMagr), ValidStateEndTime(ValidStateEndTime), DataMagr(dataMagr) {}

    MIMUStatus::StatusPack MIMUStatus::GetStatusPackSafely() {
        LOCK_MIMU_STATUS
        return {StateManager::CurStatus, StateManager::ValidStateEndTime, DataManager::CurStatus};
    }
}