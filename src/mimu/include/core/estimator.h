#ifndef MIMU_ESTIMATOR_H
#define MIMU_ESTIMATOR_H

#include "ctraj/core/spline_bundle.h"
#include "config/configor.h"
#include "ctraj/core/trajectory_estimator.h"
#include "sensor/imu.h"
#include "core/bias_filter.h"
#include "core/calib_param_manager.h"

namespace ns_mimu {
    using namespace magic_enum::bitwise_operators;

    struct MIMUOptOption {
        enum class Option : std::uint32_t {
            /**
             * @brief options
             */
            NONE = 1 << 0,
            OPT_SO3 = 1 << 1,
            OPT_VEL = 1 << 2,
            OPT_BA = 1 << 3,
            OPT_BG = 1 << 4,
            OPT_GRAVITY = 1 << 5,
            OPT_SO3_BiToBr = 1 << 6,
            OPT_POS_BiInBr = 1 << 7,
            OPT_TIME_OFFSET_BiToBr = 1 << 8,
            ALL = OPT_SO3 | OPT_VEL | OPT_BA | OPT_BG | OPT_GRAVITY | OPT_SO3_BiToBr | OPT_POS_BiInBr | OPT_TIME_OFFSET_BiToBr
        };

        static bool IsOptionWith(Option desired, Option curOption) {
            return (desired == (desired & curOption));
        }

         /**
         * @brief override operator '<<' for type 'Option'
         */
        friend std::ostream &operator<<(std::ostream &os, const Option &curOption) {
            std::stringstream stream;
            int count = 0;
            if (IsOptionWith(Option::OPT_SO3, curOption)) {
                stream << "OPT_SO3";
                ++count;
            }
            if (IsOptionWith(Option::OPT_VEL, curOption)) {
                stream << " | OPT_VEL";
                ++count;
            }
            if (IsOptionWith(Option::OPT_BA, curOption)) {
                stream << " | OPT_BA";
                ++count;
            }
            if (IsOptionWith(Option::OPT_BG, curOption)) {
                stream << " | OPT_BG";
                ++count;
            }
            if (IsOptionWith(Option::OPT_GRAVITY, curOption)) {
                stream << " | OPT_GRAVITY";
                ++count;
            }
            if (IsOptionWith(Option::OPT_SO3_BiToBr, curOption)) {
                stream << " | OPT_SO3_BiToBr";
                ++count;
            }
            if (IsOptionWith(Option::OPT_POS_BiInBr, curOption)) {
                stream << " | OPT_POS_BiInBr";
                ++count;
            }
            if (IsOptionWith(Option::OPT_TIME_OFFSET_BiToBr, curOption)) {
                stream << " | OPT_TIME_OFFSET_BiToBr";
                ++count;
            }
            if (count == 0) {
                os << "NONE";
            } else if (count == 11) {
                os << "ALL";
            } else {
                std::string str = stream.str();
                if (str.at(1) == '|') {
                    str = str.substr(3, str.size() - 3);
                }
                os << str;
            }
            return os;
        };
    };

    using MimuOpt = MIMUOptOption::Option;

    class Estimator : public ceres::Problem {
    public:
        using Ptr = std::shared_ptr<Estimator>;
        using SplineBundleType = ns_ctraj::SplineBundle<Configor::Prior::SplineOrder>;
        using SplineMetaType = ns_ctraj::SplineMeta<Configor::Prior::SplineOrder>;

    private:
        Configor::Ptr configor;
        SplineBundleType::Ptr splines;


        std::shared_ptr<Eigen::Vector3d> gravity;
        std::shared_ptr<Eigen::Vector3d> ba, bg;


        std::map<std::string, std::shared_ptr<Eigen::Vector3d>> bas, bgs;

        // manifolds
        static std::shared_ptr<ceres::EigenQuaternionManifold> QUATER_MANIFOLD;
        static std::shared_ptr<ceres::SphereManifold<3>> GRAVITY_MANIFOLD;

        // involved knots recoder: [spline, knot, count]
        std::map<long, std::map<std::size_t, int>> knotRecoder;

    public:
        Estimator(Configor::Ptr configor, SplineBundleType::Ptr splines,
                  const std::shared_ptr<Eigen::Vector3d> &gravity, const std::shared_ptr<Eigen::Vector3d> &ba,
                  const std::shared_ptr<Eigen::Vector3d> &bg);

        static Ptr Create(const Configor::Ptr &configor, const SplineBundleType::Ptr &splines,
                          const std::shared_ptr<Eigen::Vector3d> &gravity, const std::shared_ptr<Eigen::Vector3d> &ba,
                          const std::shared_ptr<Eigen::Vector3d> &bg);

        Estimator(Configor::Ptr configor, SplineBundleType::Ptr splines,
                  const std::shared_ptr<Eigen::Vector3d> &gravity, 
                  const std::map<std::string, std::shared_ptr<Eigen::Vector3d>> &bas,
                  const std::map<std::string, std::shared_ptr<Eigen::Vector3d>> &bgs);

        static Ptr Create(const Configor::Ptr &configor, const SplineBundleType::Ptr &splines,
                          const std::shared_ptr<Eigen::Vector3d> &gravity, 
                          const std::map<std::string, std::shared_ptr<Eigen::Vector3d>> &bas,
                          const std::map<std::string, std::shared_ptr<Eigen::Vector3d>> &bgs);

        static ceres::Problem::Options DefaultProblemOptions();

        static ceres::Solver::Options
        DefaultSolverOptions(int threadNum = -1, bool toStdout = true, bool useCUDA = false);

        ceres::Solver::Summary Solve(const ceres::Solver::Options &options = Estimator::DefaultSolverOptions());

        Eigen::MatrixXd GetHessianMatrix();

        void ShowKnotStatus() const;

    public:

        void AddGyroMeasurement(const IMUFrame::Ptr &frame, const std::string &topic, MimuOpt option, double weight);

        void AddGyroMeasurementWithConstBias(const IMUFrame::Ptr &frame, MimuOpt option, double weight);

        void AddGyroMeasurementWithConstBias(const IMUFrame::Ptr &frame, const std::string &topic, MimuOpt option, double weight);

        void AddVelIntegration(const std::string &topic, const Eigen::Vector3d &bVec,
                               const Eigen::Matrix3d &AMat, Eigen::Vector3d *sVel, Eigen::Vector3d *eVel,
                               double dt, MimuOpt option, double weight);
        
        
        void AddVelPIMForGravityRecovery(double dt, const Eigen::Vector3d &deltaVel, const Eigen::Vector3d &velPim,
                                         MimuOpt option, double weight);

        ceres::ResidualBlockId AddAcceBiasPriori(const BiasFilter::StatePack &priori, MimuOpt option);

        ceres::ResidualBlockId AddGyroBiasPriori(const BiasFilter::StatePack &priori, MimuOpt option);

        ceres::ResidualBlockId AddGyroBiasPriori(const BiasFilter::StatePack &priori, const std::string &topic, MimuOpt option);

        std::vector<ceres::ResidualBlockId> AddSo3SplineTailConstraint(MimuOpt option, double weight);

        void AddRotationConstraint(double time, const Sophus::SO3d &value, MimuOpt option, double weight);

    protected:
        void AddSo3KnotsData(std::vector<double *> &paramBlockVec, const SplineBundleType::So3SplineType &spline,
                             const SplineMetaType &splineMeta, bool setToConst);

        void AddRdKnotsData(std::vector<double *> &paramBlockVec, const SplineBundleType::RdSplineType &spline,
                            const SplineMetaType &splineMeta, bool setToConst);

        static Eigen::MatrixXd CRSMatrix2EigenMatrix(ceres::CRSMatrix *jacobian_crs_matrix);
    };
}

#endif //MIMU_ESTIMATOR_H
