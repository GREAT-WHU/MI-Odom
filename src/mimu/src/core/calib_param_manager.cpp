#include "core/calib_param_manager.h"
#include "spdlog/fmt/bundled/color.h"
#include "util/utils.hpp"
#include "tiny-viewer/object/imu.h"
#include "tiny-viewer/object/radar.h"
#include "tiny-viewer/entity/line.h"

namespace ns_mimu {

    CalibParamManager::CalibParamManager() {}

    CalibParamManager::Ptr CalibParamManager::Create() {
        return std::make_shared<CalibParamManager>();
    }

    void CalibParamManager::Save(const std::string &filename, CerealArchiveType::Enum archiveType) const {
        std::ofstream file(filename, std::ios::out);
        auto ar = GetOutputArchiveVariant(file, archiveType);
        SerializeByOutputArchiveVariant(ar, archiveType, cereal::make_nvp("CalibParam", *this));
    }

    void CalibParamManager::ShowParamStatus() {
        std::stringstream stream;
#define ITEM(name) fmt::format(fmt::emphasis::bold | fmt::fg(fmt::color::green), name)
#define PARAM(name) fmt::format(fmt::emphasis::bold, name)
#define STREAM_PACK(obj) stream << "-- " << obj << std::endl;

        constexpr std::size_t n = 70;

        STREAM_PACK(std::string(25, '-'))
        STREAM_PACK(ITEM("calibration parameters") << " --")
        STREAM_PACK(std::string(n, '-'))

        // -------------------------
        STREAM_PACK(ITEM("EXTRI"))
        // -------------------------
        STREAM_PACK("")

        for (const auto &[imuTopic, _]: CalibParamManager::SO3_IjToIr) {
            STREAM_PACK("IMU: '" << imuTopic << "'")
            // const auto EULER_BiToBr = EXTRI.EULER_BiToBr_DEG(imuTopic);
            const auto QUA_IjToIr = (*SO3_IjToIr[imuTopic]).unit_quaternion();
            STREAM_PACK(PARAM("Qua_IjToIr: ") << FormatValueVector<double>(
                    {"Qx", "Qy", "Qz", "Qw"}, {QUA_IjToIr.x(), QUA_IjToIr.y(), QUA_IjToIr.z(), QUA_IjToIr.w()}))

            const auto POS_IjInIr_ = *POS_IjInIr[imuTopic];
            STREAM_PACK(PARAM("  POS_IjInIr: ") << FormatValueVector<double>(
                    {"Px", "Py", "Pz"}, {POS_IjInIr_(0), POS_IjInIr_(1), POS_IjInIr_(2)}))
            STREAM_PACK("")

        }

        STREAM_PACK(std::string(n, '-'))
        // ----------------------------
        STREAM_PACK(ITEM("TEMPORAL"))
        // ----------------------------
        STREAM_PACK("")

        for (const auto &[imuTopic, _]: CalibParamManager::SO3_IjToIr) {
            STREAM_PACK("IMU: '" << imuTopic << "'")
            const auto TIME_OFFSET_IjToIr_ = *TIME_OFFSET_IjToIr.at(imuTopic);
            STREAM_PACK(fmt::format("{}: {:+011.6f} (s)", PARAM("TIME_OFFSET_IjToIr"), TIME_OFFSET_IjToIr_))
            STREAM_PACK("")
        }
        STREAM_PACK("")
        STREAM_PACK(std::string(n, '-'))

        spdlog::info("the detail calibration parameters are below: \n{}", stream.str());

#undef ITEM
#undef PARAM
    }

    CalibParamManager::Ptr
    CalibParamManager::AlignParamToNewSensor(const Sophus::SE3d &SE3_BcToNew, double TF_BcToNew) const {
        auto alignedParam = CalibParamManager::Create();
        *alignedParam = *this;
        for (const auto &[imuTopic, _]: alignedParam->SO3_IjToIr) {
            auto alignedSE3 = SE3_BcToNew * alignedParam->SE3_IjToIr(imuTopic);

            alignedParam->SO3_IjToIr[imuTopic] = std::make_shared<Sophus::SO3d>(alignedSE3.so3());
            alignedParam->POS_IjInIr[imuTopic] = std::make_shared<Eigen::Vector3d>(alignedSE3.translation());

            *alignedParam->TIME_OFFSET_IjToIr[imuTopic] += TF_BcToNew;
        }
        return alignedParam;
    }

    Sophus::SE3d CalibParamManager::SE3_IjToIr(const std::string &imuTopic) const {
        return {*SO3_IjToIr.at(imuTopic), *POS_IjInIr.at(imuTopic)};
    }

    std::map<const double *, std::string> CalibParamManager::GetParamAddressWithDesc() {
        std::map<const double *, std::string> infoMap;

#define SAVE_EXTRI_INFO(param) infoMap.insert(std::make_pair(param.data(), #param));
            // imu
            for (const auto &[topic, data]: SO3_IjToIr) {
                infoMap.insert({(*data).data(), "SO3_IjToIr[" + topic + "]"});
            }
            for (const auto &[topic, data]: POS_IjInIr) {
                infoMap.insert({(*data).data(), "POS_IjInIr[" + topic + "]"});
            }
            for (const auto &[topic, data]: TIME_OFFSET_IjToIr) {
                    infoMap.insert({&(*data), "TIME_OFFSET_IjToIr[" + topic + "]"});
            }

#undef SAVE_EXTRI_INFO

        return infoMap;
    }

    void CalibParamManager::VisualizationSensors(ns_viewer::Viewer &viewer) const {
        auto SE3_BcToBc = Sophus::SE3f();
        auto centerIMU = ns_viewer::IMU::Create(
                ns_viewer::Posef(SE3_BcToBc.so3().matrix(), SE3_BcToBc.translation()), 0.1,
                ns_viewer::Colour(0.3f, 0.3f, 0.3f, 1.0f)
        );
        viewer.AddEntity(centerIMU);

        for (const auto &[imuTopic, _]: CalibParamManager::SO3_IjToIr) {
            auto BiToBc = SE3_IjToIr(imuTopic).cast<float>();
            auto imu = ns_viewer::IMU::Create(
                    ns_viewer::Posef(BiToBc.so3().matrix(), BiToBc.translation()), 0.1
            );
            auto line = ns_viewer::Line::Create(
                    Eigen::Vector3f::Zero(), BiToBc.translation().cast<float>(), ns_viewer::Colour::Black()
            );
            viewer.AddEntity({imu, line});
        }
    }
}
