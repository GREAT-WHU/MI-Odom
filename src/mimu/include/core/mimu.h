#ifndef MIMU_MIMU_H
#define MIMU_MIMU_H

#include "config/configor.h"
#include "ros/ros.h"
#include "core/state_manager.h"
#include "view/viewer.h"

namespace ns_mimu {
    class MIMU {
    public:
        using Ptr = std::shared_ptr<MIMU>;

    private:
        // ros-related members
        ros::NodeHandlePtr handler;
        Configor::Ptr configor;

        ros::Publisher statePublisher;

        DataManager::Ptr dataMagr;
        StateManager::Ptr stateMagr;

        Viewer::Ptr viewer;

        std::shared_ptr<std::thread> stateMagrThread;
        std::shared_ptr<std::thread> viewerThread;

    public:
        MIMU() = default;
        void Replay(const Configor::Ptr& c, const std::string& path, double skip);
        explicit MIMU(const Configor::Ptr &configor);

        static Ptr Create(const Configor::Ptr &configor);

        void Run();

        void Save();

    protected:
        // void PublishMIMUState(const MIMUStatus::StatusPack &status);
    };
}

#endif //MIMU_MIMU_H
