#ifndef MIMU_STATUS_H
#define MIMU_STATUS_H

#include "exception"
#include "string"
#include "util/enum_cast.hpp"
#include "mutex"

namespace ns_mimu {
    struct Status : std::exception {
        enum class Flag {
            FINE, WARNING, ERROR, CRITICAL
        };
    public:
        Flag flag;
        std::string what;

        Status(Flag flag, std::string what) : flag(flag), what(std::move(what)) {}

        Status() : flag(Flag::FINE), what() {}
    };

    using namespace magic_enum::bitwise_operators;

#define LOCK_MIMU_STATUS std::unique_lock<std::mutex> statusLock(MIMUStatus::StatusMutex);

    class MIMUStatus {
    public:
        struct StateManager {
            enum class Status : std::uint32_t {
                /**
                 * @brief options
                 */
                NONE = 1 << 0,
                HasInitialized = 1 << 1,
                ShouldQuit = 1 << 2,
                NewStateNeedToDraw = 1 << 3,
                NewStateNeedToPublish = 1 << 4,
            };

            static Status CurStatus;

            static double ValidStateEndTime;
        };

        struct DataManager {
            enum class Status : std::uint32_t {
                /**
                 * @brief options
                 */
                NONE = 1 << 0,
                IMUArrayForInitIsReady = 1 << 1,
            };

            static Status CurStatus;
        };

        struct StatusPack {
        public:
            StateManager::Status StateMagr;
            double ValidStateEndTime;

            DataManager::Status DataMagr;

        public:
            StatusPack(StateManager::Status stateMagr, double ValidStateEndTime, DataManager::Status dataMagr);
        };

    public:
        static std::mutex StatusMutex;

    public:
        template<class EnumType>
        static bool IsWith(EnumType desired, EnumType current) {
            return (desired == (desired & current));
        }

        static StatusPack GetStatusPackSafely();

    };
}

#endif //MIMU_STATUS_H
