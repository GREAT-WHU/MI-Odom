#ifndef MIMU_CONFIGOR_H
#define MIMU_CONFIGOR_H

#include "cereal/archives/json.hpp"
#include "cereal/cereal.hpp"
#include "cereal/types/vector.hpp"
#include "cereal/types/set.hpp"
#include "util/utils.hpp"
#include "util/enum_cast.hpp"
#include "core/calib_param_manager.h"
#include "sensor/imu_data_loader.h"

namespace ns_mimu {
    struct Configor {
    public:
        using Ptr = std::shared_ptr<Configor>;

    public:
        struct DataStream {
            struct IMUConfig {
            public:
                std::string Type;
                std::string Intrinsics;

                IMUConfig() = default;

            public:
                template<class Archive>
                void serialize(Archive &ar) {
                    ar(CEREAL_NVP(Type), CEREAL_NVP(Intrinsics));
                }
            };

            std::string ReferIMU;
            std::map<std::string, IMUConfig> IMUTopics;
            std::vector<std::string> NonRefIMUTopicNames;

            std::string IMUMsgType;

            CalibParamManager CalibParam;

            std::string OutputPath;

        public:
            template<class Archive>
            void serialize(Archive &ar) {
                ar(CEREAL_NVP(ReferIMU), CEREAL_NVP(IMUTopics),
                   CEREAL_NVP(IMUMsgType), CEREAL_NVP(OutputPath));
            }
        } dataStream;

        struct Prior {
            static constexpr int SplineOrder = 3;

            double GravityNorm;

            double SO3SplineKnotDist;
            double AccSplineKnotDist;

            double AcceWeight;
            double AcceBiasRandomWalk;
            double GyroWeight;
            double GyroBiasRandomWalk;

            double CauchyLossForRadarFactor;

        public:
            template<class Archive>
            void serialize(Archive &ar) {
                ar(
                        CEREAL_NVP(GravityNorm),
                        CEREAL_NVP(SO3SplineKnotDist), CEREAL_NVP(AccSplineKnotDist),
                        CEREAL_NVP(AcceWeight), CEREAL_NVP(AcceBiasRandomWalk),
                        CEREAL_NVP(GyroWeight), CEREAL_NVP(GyroBiasRandomWalk),
                        CEREAL_NVP(CauchyLossForRadarFactor)
                );
            }
        } prior{};

        struct Preference {
            /**
             * when the mode is 'DEBUG_MODE', then:
             * 1. the solving information from ceres would be output on the console
             */
            static bool DEBUG_MODE;

            static std::string SO3Spline;
            static std::string AccSpline;

            static double StatePublishDelay;

            std::uint32_t IMUMsgQueueSize;
            std::uint32_t IncrementalOptRate;

            bool OutputResultsWithTimeAligned;

            bool VisualizeVelocityInBody; // not used
            bool OptTemporalParams;
            static double TimeOffsetPadding;

        public:
            template<class Archive>
            void serialize(Archive &ar) {
                ar(
                        CEREAL_NVP(IMUMsgQueueSize), CEREAL_NVP(IncrementalOptRate), 
                        CEREAL_NVP(OutputResultsWithTimeAligned), CEREAL_NVP(VisualizeVelocityInBody),
                        CEREAL_NVP(OptTemporalParams), CEREAL_NVP(TimeOffsetPadding)
                );
            }
        } preference{};

    public:
        Configor();

        static Ptr Create();

        // load configure information from the xml file
        static Configor::Ptr
        Load(const std::string &filename, CerealArchiveType::Enum archiveType = CerealArchiveType::Enum::YAML);

        // load configure information from the xml file
        void Save(const std::string &filename, CerealArchiveType::Enum archiveType = CerealArchiveType::Enum::YAML);

        // print the main fields
        void PrintMainFields();

        // init the parameters
        void InitializeParameters();

    public:
        template<class Archive>
        void serialize(Archive &ar) {
            ar(
                    cereal::make_nvp("DataStream", dataStream),
                    cereal::make_nvp("Prior", prior),
                    cereal::make_nvp("Preference", preference)
            );
        }
    };
}


#endif //MIMU_CONFIGOR_H
