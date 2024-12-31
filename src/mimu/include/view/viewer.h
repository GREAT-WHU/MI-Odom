#ifndef MIMU_VIEWER_H
#define MIMU_VIEWER_H

#include "tiny-viewer/core/multi_viewer.h"
#include "config/configor.h"
#include "core/state_manager.h"

namespace ns_mimu {
    class Viewer : protected ns_viewer::MultiViewer {
    public:
        using Ptr = std::shared_ptr<Viewer>;

    private:
        Configor::Ptr configor;
        StateManager::Ptr stateMagr;

        std::map<std::string, std::vector<std::size_t>> lastEntities;

        std::vector<std::pair<Eigen::Vector3d, ns_viewer::Colour>> virMarkers;

        static std::string VR_WIN_NAME;
        static std::string SPLINE_WIN_NAME;

    public:
        Viewer(const ns_viewer::MultiViewerConfigor &viewerConfigor, Configor::Ptr configor,
               StateManager::Ptr stateManager);

        static Ptr Create(const Configor::Ptr &configor, const StateManager::Ptr &stateManager);

        void RunViewer();

    protected:
        void InitializeViewer(const MIMUStatus::StatusPack &status);

        void UpdateSplineWindow(const MIMUStatus::StatusPack &status);

        void UpdateVRWindow(const MIMUStatus::StatusPack &status);

        void InitVirtualMarkers(int n, double r);

        bool InitSceneFromObj(const std::string &plyFilename, int n);
    };
}


#endif //MIMU_VIEWER_H
