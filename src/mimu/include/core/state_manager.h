#ifndef MIMU_STATE_MANAGER_H
#define MIMU_STATE_MANAGER_H

#include <utility>
#include "core/data_manager.h"
#include "core/estimator.h"
#include "ctraj/factor/marginalization_factor.h"
#include "core/status.h"
#include "core/bias_filter.h"

namespace ns_mimu {
#define LOCK_STATES std::unique_lock<std::mutex> statesLock(StateManager::StatesMutex);

    class StateManager {
    public:
        using Ptr = std::shared_ptr<StateManager>;
        using SplineBundleType = ns_ctraj::SplineBundle<Configor::Prior::SplineOrder>;

        struct StatePack {
        public:
            double timestamp{};
            Sophus::SO3d SO3_CurToRef;

            Eigen::Vector3d gravity;

            StatePack(double timestamp, const Sophus::SO3d &so3CurToRef, Eigen::Vector3d gravity);

            StatePack();


        public:
            template<class Archive>
            void serialize(Archive &ar) {
                ar(CEREAL_NVP(timestamp), CEREAL_NVP(SO3_CurToRef), CEREAL_NVP(gravity)
                );
            }
        };

    private:
        DataManager::Ptr dataMagr;
        Configor::Ptr configor;

        // spline bundles that keep two b-splines,  the rotation spline, velocity spline,
        SplineBundleType::Ptr splines;
        // the gravity represented in the world frame (only used in initialization)
        std::shared_ptr<Eigen::Vector3d> gravity;

        // the biases of acceleration and gyroscope
        std::map<std::string, std::shared_ptr<Eigen::Vector3d>> bas, bgs;

        ns_ctraj::MarginalizationInfo::Ptr margInfo;

        std::map<std::string, BiasFilter::Ptr> bgsFilters;

        std::map<int, double *> lastKeepSo3KnotAdd;
        std::map<int, double *> lastKeepVelKnotAdd;



    public:
        // mutexes employed in multi-thread framework
        static std::mutex StatesMutex;

    public:
        StateManager(DataManager::Ptr dataMagr, Configor::Ptr configor);

        static Ptr Create(const DataManager::Ptr &dataMagr, const Configor::Ptr &configor);

        void Run();
        void RefineLeverArms(double end);

        [[nodiscard]] std::optional<StatePack> GetStatePackSafely(double t) const;

        [[nodiscard]] std::vector<std::optional<StatePack>> GetStatePackSafely(const std::vector<double> &times) const;

        [[nodiscard]] const SplineBundleType::Ptr &GetSplines() const;

        [[nodiscard]] const BiasFilter::Ptr &GetBgFilter(const std::string &topic) const;

    protected:
        // --------------
        // initialization
        // --------------

        bool PerformInitialization();

        [[nodiscard]] inline SplineBundleType::Ptr CreateSplines(double sTime, double eTime) const;

        void InitializeSO3Spline(const std::list<IMUFrame::Ptr> &imuData);

        void MarginalizationInInit(const Estimator::Ptr &estimator);

        void InitializeGyroBiasFilters(double sTime);

        void UpdateGyroBiasFilters(const Estimator::Ptr &estimator, double eTime);

        // ---------
        // front end
        // ---------

        bool IncrementalOptimization(const MIMUStatus::StatusPack &status);

        void PreOptimization(const std::map<std::string, std::list<IMUFrame::Ptr>> &imuDataSeqs);


        static auto ExtractRange(const std::list<IMUFrame::Ptr> &data, double st, double et) {
            auto sIter = std::find_if(data.begin(), data.end(), [st](const IMUFrame::Ptr &frame) {
                return frame->GetTimestamp() > st;
            });
            auto eIter = std::find_if(data.rbegin(), data.rend(), [et](const IMUFrame::Ptr &frame) {
                return frame->GetTimestamp() < et;
            }).base();
            return std::pair(sIter, eIter);
        }

        void ShowSplineStatus() const;

        void ShowCalibParamStatus() const;

        // -----------------------------
        // small help template functions
        // -----------------------------

        template<class SplineType>
        void MarginalizeKnotsToSet(std::set<double *> &blocks, int oldSize, int newSize, SplineType &spline) {
            /**
             * example, order: 3, knot size: 9, knots from '0'-th to '8'-th
             * | start time for data piece                | end time for data piece
             * [  (O)   (O)   (O)   (O)   (O)   (O)   (O)   (O)   (O) ]
             *     |-----------------|                       | max time for order-4 spline
             *              | the knots which would be marginalized, i.e., from '0'-th to '(kSize - 2 * order)'-th
             *                                                       i.e., from '0'-th to '3'-th
             *  In this way, there would be 5 kept knots.
             */
            for (int i = std::max(0, oldSize - 2 * Configor::Prior::SplineOrder + 1);
                 i <= newSize - 2 * Configor::Prior::SplineOrder; ++i) {
                blocks.insert(spline.GetKnot(i).data());
            }
        }

        template<int Dime1, int Dime2>
        inline std::optional<Eigen::Matrix<double, Dime1, Dime2, Eigen::RowMajor>>
        ObtainVarMatFromEstimator(const std::pair<const double *, const double *> &par, const Estimator::Ptr &est) {
            // compute the covariance of a parameter pair based on the estimator
            ceres::Covariance covariance({});
            auto res = covariance.Compute({par}, est.get());
            if (res) {
                Eigen::Matrix<double, Dime1, Dime2, Eigen::RowMajor> cov;
                covariance.GetCovarianceBlock(par.first, par.second, cov.data());
                return cov;
            } else {
                return {};
            }
        }

        static void LinearExtendKnotTo(SplineBundleType::RdSplineType &spline, double t);

        static void LinearExtendKnotTo(SplineBundleType::So3SplineType &spline, double t);
    };
}


#endif //MIMU_STATE_MANAGER_H
