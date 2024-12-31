#ifndef MIMU_CALIB_PARAM_MANAGER_H
#define MIMU_CALIB_PARAM_MANAGER_H

#include "ctraj/view/traj_viewer.h"
#include "cereal/types/map.hpp"
#include "spdlog/spdlog.h"
#include "util/cereal_archive_helper.hpp"
#include "ctraj/utils/sophus_utils.hpp"

namespace ns_mimu {
    class CalibParamManager {
    public:
        using Ptr = std::shared_ptr<CalibParamManager>;

    public:
        // trans radian angle to degree angle
        constexpr static double RAD_TO_DEG = 180.0 / M_PI;
        // trans degree angle to radian angle
        constexpr static double DEG_TO_RAD = M_PI / 180.0;

    public:
        // imus to reference imu
        std::map<std::string, std::shared_ptr<Sophus::SO3d>> SO3_IjToIr;
        std::map<std::string, std::shared_ptr<Eigen::Vector3d>> POS_IjInIr;
        std::map<std::string, std::shared_ptr<double>> TIME_OFFSET_IjToIr;
    public:

        // the constructor
        explicit CalibParamManager();

        // the creator
        static CalibParamManager::Ptr Create();

        // save the parameters to file using cereal library
        void
        Save(const std::string &filename, CerealArchiveType::Enum archiveType = CerealArchiveType::Enum::YAML) const;

        // print the parameters in the console
        void ShowParamStatus();

        // lie algebra vector space se3
        [[nodiscard]] Sophus::SE3d SE3_IjToIr(const std::string &imuTopic) const;

        [[nodiscard]] CalibParamManager::Ptr
        AlignParamToNewSensor(const Sophus::SE3d &SE3_BcToNew, double TF_BcToNew) const;

        std::map<const double *, std::string> GetParamAddressWithDesc();

        void VisualizationSensors(ns_viewer::Viewer &viewer) const;

    public:
        // Serialization
        template<class Archive>
        void serialize(Archive &archive) {
            archive(CEREAL_NVP(SO3_IjToIr), CEREAL_NVP(POS_IjInIr), CEREAL_NVP(TIME_OFFSET_IjToIr));
        }

    };
}


#endif //MIMU_CALIB_PARAM_MANAGER_H
