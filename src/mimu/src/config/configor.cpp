#include "config/configor.h"

namespace ns_mimu {
    // -------------------
    // static member field
    // -------------------
    std::string Configor::Preference::SO3Spline = "so3";
    std::string Configor::Preference::AccSpline = "acc";

    double Configor::Preference::StatePublishDelay = 0.05;
    double Configor::Preference::TimeOffsetPadding = 0.03;

    bool Configor::Preference::DEBUG_MODE = false;

    Configor::Configor() = default;

    Configor::Ptr Configor::Create() {
        return std::make_shared<Configor>();
    }

    Configor::Ptr Configor::Load(const std::string &filename, CerealArchiveType::Enum archiveType) {
        auto configor = Configor::Create();
        std::ifstream file(filename, std::ios::in);
        auto ar = GetInputArchiveVariant(file, archiveType);
        SerializeByInputArchiveVariant(ar, archiveType, cereal::make_nvp("Configor", *configor));
        return configor;
    }

    void Configor::Save(const std::string &filename, CerealArchiveType::Enum archiveType) {
        std::ofstream file(filename, std::ios::out);
        auto ar = GetOutputArchiveVariant(file, archiveType);
        SerializeByOutputArchiveVariant(ar, archiveType, cereal::make_nvp("Configor", *this));
    }

    void Configor::PrintMainFields() {
#define DESC_FIELD(field) #field, field
#define DESC_FORMAT "\n{:>35}: {}"
        spdlog::info(
                "main fields of configor:"
                DESC_FORMAT
                DESC_FORMAT
                DESC_FORMAT
                DESC_FORMAT
                DESC_FORMAT

                DESC_FORMAT
                DESC_FORMAT
                DESC_FORMAT
                DESC_FORMAT
                DESC_FORMAT
                DESC_FORMAT
                DESC_FORMAT
                DESC_FORMAT
                DESC_FORMAT
                DESC_FORMAT

                DESC_FORMAT
                DESC_FORMAT
                DESC_FORMAT
                DESC_FORMAT,

                DESC_FIELD(dataStream.ReferIMU),

                DESC_FIELD(dataStream.IMUMsgType),
                DESC_FIELD(dataStream.OutputPath),

                DESC_FIELD(prior.SplineOrder),
                DESC_FIELD(prior.GravityNorm),
                DESC_FIELD(prior.SO3SplineKnotDist),
                DESC_FIELD(prior.AccSplineKnotDist),
                DESC_FIELD(prior.AcceWeight),
                DESC_FIELD(prior.AcceBiasRandomWalk),
                DESC_FIELD(prior.GyroWeight),
                DESC_FIELD(prior.GyroBiasRandomWalk),
                DESC_FIELD(prior.CauchyLossForRadarFactor),

                DESC_FIELD(preference.IMUMsgQueueSize),
                DESC_FIELD(preference.IncrementalOptRate),
                DESC_FIELD(preference.OutputResultsWithTimeAligned)
        );

        dataStream.CalibParam.ShowParamStatus();

#undef DESC_FIELD
#undef DESC_FORMAT
    }

    void Configor::InitializeParameters() {
        // extrinsic and temporal parameters
        for (const auto &[topic, imuConfig]: dataStream.IMUTopics) {
            // allocate memory
            {
                dataStream.CalibParam.SO3_IjToIr[topic] = std::make_shared<Sophus::SO3d>(Sophus::SO3d());
                dataStream.CalibParam.POS_IjInIr[topic] = std::make_shared<Eigen::Vector3d>(0.0, 0.0, 0.0);
                dataStream.CalibParam.TIME_OFFSET_IjToIr[topic] = std::make_shared<double>(0.0);
 
                if (topic != dataStream.ReferIMU) {
                    dataStream.NonRefIMUTopicNames.push_back(topic);
                }
            }
        }
    }
}
