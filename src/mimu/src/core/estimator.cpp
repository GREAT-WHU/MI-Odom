#include <utility>
#include "core/estimator.h"
#include "factor/imu_gyro_factor.hpp"
#include "factor/gravity_factor.hpp"
#include "factor/imu_acce_factor.hpp"
#include "factor/bias_factor.hpp"
#include "factor/tail_factor.hpp"
#include "factor/spline_factor.hpp"
#include "factor/vel_preintegration_factor.hpp"
#include "factor/vel_integration_factor.hpp"

namespace ns_mimu {

    std::shared_ptr<ceres::EigenQuaternionManifold> Estimator::QUATER_MANIFOLD(new ceres::EigenQuaternionManifold());
    std::shared_ptr<ceres::SphereManifold<3>> Estimator::GRAVITY_MANIFOLD(new ceres::SphereManifold<3>());

    ceres::Problem::Options Estimator::DefaultProblemOptions() {
        return ns_ctraj::TrajectoryEstimator<Configor::Prior::SplineOrder>::DefaultProblemOptions();
    }

    ceres::Solver::Options Estimator::DefaultSolverOptions(int threadNum, bool toStdout, bool useCUDA) {
        auto defaultSolverOptions = ns_ctraj::TrajectoryEstimator<Configor::Prior::SplineOrder>::DefaultSolverOptions(
                threadNum, toStdout, useCUDA
        );
        if (!useCUDA) {
            defaultSolverOptions.linear_solver_type = ceres::DENSE_SCHUR;
        }
        defaultSolverOptions.trust_region_strategy_type = ceres::DOGLEG;
        return defaultSolverOptions;
    }

    Estimator::Estimator(Configor::Ptr configor, SplineBundleType::Ptr splines,
                         const std::shared_ptr<Eigen::Vector3d> &gravity, const std::shared_ptr<Eigen::Vector3d> &ba,
                         const std::shared_ptr<Eigen::Vector3d> &bg)
            : ceres::Problem(DefaultProblemOptions()), configor(std::move(configor)),
              splines(std::move(splines)), gravity(gravity), ba(ba), bg(bg) {}

    Estimator::Ptr Estimator::Create(const Configor::Ptr &configor, const SplineBundleType::Ptr &splines,
                                     const std::shared_ptr<Eigen::Vector3d> &gravity,
                                     const std::shared_ptr<Eigen::Vector3d> &ba,
                                     const std::shared_ptr<Eigen::Vector3d> &bg) {
        return std::make_shared<Estimator>(configor, splines, gravity, ba, bg);
    }

    Estimator::Estimator(Configor::Ptr configor, SplineBundleType::Ptr splines,
                         const std::shared_ptr<Eigen::Vector3d> &gravity, 
                         const std::map<std::string, std::shared_ptr<Eigen::Vector3d>> &bas,
                         const std::map<std::string, std::shared_ptr<Eigen::Vector3d>> &bgs)
            : ceres::Problem(DefaultProblemOptions()), configor(std::move(configor)),
              splines(std::move(splines)), gravity(gravity), bas(bas), bgs(bgs) {
                ba = std::make_shared<Eigen::Vector3d>(0.0, 0.0, 0.0);
                bg = std::make_shared<Eigen::Vector3d>(0.0, 0.0, 0.0);
              }

    Estimator::Ptr Estimator::Create(const Configor::Ptr &configor, const SplineBundleType::Ptr &splines,
                                     const std::shared_ptr<Eigen::Vector3d> &gravity,
                                     const std::map<std::string, std::shared_ptr<Eigen::Vector3d>> &bas,
                                     const std::map<std::string, std::shared_ptr<Eigen::Vector3d>> &bgs) {
        return std::make_shared<Estimator>(configor, splines, gravity, bas, bgs);
    }

    /**
     * param blocks:
     * [ SO3 | ... | SO3 | BG | SO3_IjToIr | TIME_OFFSET_IjToIr ]
     */
    void Estimator::AddGyroMeasurement(const IMUFrame::Ptr &frame, const std::string &topic, MimuOpt option, double weight) {
        // if (!splines->TimeInRangeForSo3(time, Configor::Preference::SO3Spline)) {
        //     // if this frame is not in range
        //     return;
        // }
        // prepare metas for splines
        SplineMetaType so3Meta;

        // different relative control points finding [single vs. range]
        if (MIMUOptOption::IsOptionWith(MimuOpt::OPT_TIME_OFFSET_BiToBr, option) && configor->dataStream.ReferIMU != topic) {
            double minTime = frame->GetTimestamp() - configor->preference.TimeOffsetPadding;
            double maxTime = frame->GetTimestamp() + configor->preference.TimeOffsetPadding;
            // invalid time stamp
            if (!splines->TimeInRangeForSo3(minTime, Configor::Preference::SO3Spline) ||
                !splines->TimeInRangeForSo3(maxTime, Configor::Preference::SO3Spline)) {
                return;
            }
            splines->CalculateSo3SplineMeta(Configor::Preference::SO3Spline, {{minTime, maxTime}}, so3Meta);
        } else {
            double curTime = frame->GetTimestamp() + *configor->dataStream.CalibParam.TIME_OFFSET_IjToIr.at(topic);

            // check point time stamp
            if (!splines->TimeInRangeForSo3(curTime, Configor::Preference::SO3Spline)) {
                return;
            }
            splines->CalculateSo3SplineMeta(Configor::Preference::SO3Spline, {{curTime, curTime}}, so3Meta);
        }

        auto costFunc = IMUGyroFactor<Configor::Prior::SplineOrder>::Create(so3Meta, frame, weight);

        // so3 knots
        for (int i = 0; i < static_cast<int>(so3Meta.NumParameters()); ++i) {
            costFunc->AddParameterBlock(4);
        }

        // GYRO bias
        costFunc->AddParameterBlock(3);

        // SO3_IjToIr
        costFunc->AddParameterBlock(4);

        // TIME_OFFSET_IjToIr
        costFunc->AddParameterBlock(1);

        // set residual
        costFunc->SetNumResiduals(3);

        // organize the param block vector
        std::vector<double *> paramBlockVec;

        // so3 knots param block
        AddSo3KnotsData(
                paramBlockVec, splines->GetSo3Spline(Configor::Preference::SO3Spline), so3Meta,
                !MIMUOptOption::IsOptionWith(MimuOpt::OPT_SO3, option)
        );

        // GYRO bias
        auto gyrobias = bgs.at(topic)->data();
        paramBlockVec.push_back(gyrobias);

        // SO3_IjToIr
        auto SO3_IjToIr = configor->dataStream.CalibParam.SO3_IjToIr[topic]->data();
        paramBlockVec.push_back(SO3_IjToIr);

        // TIME_OFFSET_IjToIr
        auto Time_OFFSET_IjToIr = configor->dataStream.CalibParam.TIME_OFFSET_IjToIr[topic].get();
        paramBlockVec.push_back(Time_OFFSET_IjToIr);

        // pass to problem
        this->AddResidualBlock(costFunc, nullptr, paramBlockVec);

        this->SetManifold(SO3_IjToIr, QUATER_MANIFOLD.get());

        if (!MIMUOptOption::IsOptionWith(MimuOpt::OPT_BG, option)) {
            this->SetParameterBlockConstant(gyrobias);
        }

        // if (!MIMUOptOption::IsOptionWith(MimuOpt::OPT_SO3_BiToBr, option)) {
        //     this->SetParameterBlockConstant(SO3_IjToIr);
        // }

        if (!MIMUOptOption::IsOptionWith(MimuOpt::OPT_SO3_BiToBr, option)) {
            this->SetParameterBlockConstant(SO3_IjToIr);
        }

        if (!MIMUOptOption::IsOptionWith(MimuOpt::OPT_TIME_OFFSET_BiToBr, option)) {
            this->SetParameterBlockConstant(Time_OFFSET_IjToIr);
        } else {
            this->SetParameterLowerBound(Time_OFFSET_IjToIr, 0, -configor->preference.TimeOffsetPadding);
            this->SetParameterUpperBound(Time_OFFSET_IjToIr, 0, configor->preference.TimeOffsetPadding);
        }
    }

    /**
     * param blocks:
     * [ POS_BiInBr | GRAVITY | START_VEL | END_VEL ]
     */
    void Estimator::AddVelIntegration(const std::string &topic, const Eigen::Vector3d &bVec,
                                      const Eigen::Matrix3d &AMat, Eigen::Vector3d *sVel, Eigen::Vector3d *eVel,
                                      double dt, MimuOpt option, double weight) {
        auto costFunc = VelIntegrationFactor<Configor::Prior::SplineOrder>::Create(bVec, AMat, dt, weight);


        // GRAVITY
        costFunc->AddParameterBlock(3);

        //POS_BiInBr
        costFunc->AddParameterBlock(3);

        // START_VEL
        costFunc->AddParameterBlock(3);

        // END_VEL
        costFunc->AddParameterBlock(3);

        costFunc->SetNumResiduals(3);

        // organize the param block vector
        std::vector<double *> paramBlockVec;


        auto GRAVITY = gravity->data();
        paramBlockVec.push_back(GRAVITY);

        auto POS_BiInBr = configor->dataStream.CalibParam.POS_IjInIr.at(topic)->data();
        paramBlockVec.push_back(POS_BiInBr);

        paramBlockVec.push_back(sVel->data());
        paramBlockVec.push_back(eVel->data());

        this->AddResidualBlock(costFunc, nullptr, paramBlockVec);
        this->SetManifold(GRAVITY, GRAVITY_MANIFOLD.get());

        if (!MIMUOptOption::IsOptionWith(MimuOpt::OPT_POS_BiInBr, option)) {
            this->SetParameterBlockConstant(POS_BiInBr);
            std::cout<<"lock pos:"<<std::endl;
        }
        if (!MIMUOptOption::IsOptionWith(MimuOpt::OPT_GRAVITY, option)) {
            this->SetParameterBlockConstant(GRAVITY);
            std::cout<<"lock gravity:"<<std::endl;
        }
    }

    ceres::Solver::Summary Estimator::Solve(const ceres::Solver::Options &options) {
        ceres::Solver::Summary summary;
        ceres::Solve(options, this, &summary);
        return summary;
    }

    void Estimator::AddRdKnotsData(std::vector<double *> &paramBlockVec,
                                   const Estimator::SplineBundleType::RdSplineType &spline,
                                   const Estimator::SplineMetaType &splineMeta, bool setToConst) {
        // for each segment
        for (const auto &seg: splineMeta.segments) {
            // the factor 'seg.dt * 0.5' is the treatment for numerical accuracy
            auto idxMaster = spline.ComputeTIndex(seg.t0 + seg.dt * 0.5).second;

            // from the first control point to the last control point
            for (std::size_t i = idxMaster; i < idxMaster + seg.NumParameters(); ++i) {
                auto *data = const_cast<double *>(spline.GetKnot(static_cast<int>(i)).data());

                this->AddParameterBlock(data, 3);

                paramBlockVec.push_back(data);
                // set this param block to be constant
                if (setToConst) { this->SetParameterBlockConstant(data); }

                // knot recoder
                knotRecoder[reinterpret_cast<long>(&spline)][i]++;
            }
        }
    }

    void Estimator::AddSo3KnotsData(std::vector<double *> &paramBlockVec,
                                    const Estimator::SplineBundleType::So3SplineType &spline,
                                    const Estimator::SplineMetaType &splineMeta, bool setToConst) {
        // for each segment
        for (const auto &seg: splineMeta.segments) {
            // the factor 'seg.dt * 0.5' is the treatment for numerical accuracy
            auto idxMaster = spline.ComputeTIndex(seg.t0 + seg.dt * 0.5).second;

            // from the first control point to the last control point
            for (std::size_t i = idxMaster; i < idxMaster + seg.NumParameters(); ++i) {
                auto *data = const_cast<double *>(spline.GetKnot(static_cast<int>(i)).data());
                // the local parameterization is very important!!!
                this->AddParameterBlock(data, 4, QUATER_MANIFOLD.get());

                paramBlockVec.push_back(data);
                // set this param block to be constant
                if (setToConst) { this->SetParameterBlockConstant(data); }

                // knot recoder
                knotRecoder[reinterpret_cast<long>(&spline)][i]++;
            }
        }
    }

    /**
     * param blocks:
     * [ GRAVITY ]
     */
    void Estimator::AddVelPIMForGravityRecovery(const double dt, const Eigen::Vector3d &deltaVel,
                                                const Eigen::Vector3d &velPim, MimuOpt option, double weight) {
        auto costFunc = GravityFactor::Create(dt, deltaVel, velPim, weight);

        // gravity
        costFunc->AddParameterBlock(3);

        costFunc->SetNumResiduals(3);

        // organize the param block vector
        std::vector<double *> paramBlockVec;
        paramBlockVec.push_back(gravity->data());

        this->AddResidualBlock(costFunc, nullptr, paramBlockVec);
        this->SetManifold(gravity->data(), GRAVITY_MANIFOLD.get());

        if (!MIMUOptOption::IsOptionWith(MimuOpt::OPT_GRAVITY, option)) {
            this->SetParameterBlockConstant(gravity->data());
        }
    }

    Eigen::MatrixXd Estimator::CRSMatrix2EigenMatrix(ceres::CRSMatrix *jacobian_crs_matrix) {
        Eigen::MatrixXd J(jacobian_crs_matrix->num_rows, jacobian_crs_matrix->num_cols);
        J.setZero();

        std::vector<int> jacobian_crs_matrix_rows, jacobian_crs_matrix_cols;
        std::vector<double> jacobian_crs_matrix_values;
        jacobian_crs_matrix_rows = jacobian_crs_matrix->rows;
        jacobian_crs_matrix_cols = jacobian_crs_matrix->cols;
        jacobian_crs_matrix_values = jacobian_crs_matrix->values;

        int cur_index_in_cols_and_values = 0;
        // rows is a num_rows + 1 sized array
        int row_size = static_cast<int>(jacobian_crs_matrix_rows.size()) - 1;
        // outer loop traverse rows, inner loop traverse cols and values
        for (int row_index = 0; row_index < row_size; ++row_index) {
            while (cur_index_in_cols_and_values < jacobian_crs_matrix_rows[row_index + 1]) {
                J(row_index, jacobian_crs_matrix_cols[cur_index_in_cols_and_values]) =
                        jacobian_crs_matrix_values[cur_index_in_cols_and_values];
                cur_index_in_cols_and_values++;
            }
        }
        return J;
    }

    Eigen::MatrixXd Estimator::GetHessianMatrix() {
        ceres::Problem::EvaluateOptions EvalOpts;
        ceres::CRSMatrix jacobian_crs_matrix;
        this->Evaluate(EvalOpts, nullptr, nullptr, nullptr, &jacobian_crs_matrix);
        Eigen::MatrixXd J = CRSMatrix2EigenMatrix(&jacobian_crs_matrix);
        Eigen::MatrixXd H = J.transpose() * J;
        return H;
    }

    /**
     * param blocks:
     * [ SO3 | ... | SO3 | BG ]
     */
    void Estimator::AddGyroMeasurementWithConstBias(const IMUFrame::Ptr &frame, MimuOpt option, double weight) {
        auto time = frame->GetTimestamp();

        if (!splines->TimeInRangeForSo3(time, Configor::Preference::SO3Spline)) {
            // if this frame is not in range
            return;
        }

        // prepare metas for splines
        SplineMetaType so3Meta;
        splines->CalculateSo3SplineMeta(Configor::Preference::SO3Spline, {{time, time}}, so3Meta);

        auto costFunc = IMUGyroFactorWithConstBias<Configor::Prior::SplineOrder>::Create(so3Meta, frame, weight);

        for (int i = 0; i < static_cast<int>(so3Meta.NumParameters()); ++i) {
            costFunc->AddParameterBlock(4);
        }
        // BIAS OF GYRO
        costFunc->AddParameterBlock(3);

        costFunc->SetNumResiduals(3);

        // organize the param block vector
        std::vector<double *> paramBlockVec;
        paramBlockVec.reserve(so3Meta.NumParameters() + 1);

        AddSo3KnotsData(
                paramBlockVec, splines->GetSo3Spline(Configor::Preference::SO3Spline), so3Meta,
                !MIMUOptOption::IsOptionWith(MimuOpt::OPT_SO3, option)
        );
        paramBlockVec.push_back(bg->data());

        this->AddResidualBlock(costFunc, nullptr, paramBlockVec);

        if (!MIMUOptOption::IsOptionWith(MimuOpt::OPT_BG, option)) {
            this->SetParameterBlockConstant(bg->data());
        }
    }


    /**
     * param blocks:
     * [ SO3 | ... | SO3 | BG ]
     */
    void Estimator::AddGyroMeasurementWithConstBias(const IMUFrame::Ptr &frame, const std::string &topic, MimuOpt option, double weight) {
        auto time = frame->GetTimestamp();

        if (!splines->TimeInRangeForSo3(time, Configor::Preference::SO3Spline)) {
            // if this frame is not in range
            return;
        }

        // prepare metas for splines
        SplineMetaType so3Meta;
        splines->CalculateSo3SplineMeta(Configor::Preference::SO3Spline, {{time, time}}, so3Meta);

        auto costFunc = IMUGyroFactorWithConstBias<Configor::Prior::SplineOrder>::Create(so3Meta, frame, weight);

        for (int i = 0; i < static_cast<int>(so3Meta.NumParameters()); ++i) {
            costFunc->AddParameterBlock(4);
        }
        // BIAS OF GYRO
        costFunc->AddParameterBlock(3);

        costFunc->SetNumResiduals(3);

        // organize the param block vector
        std::vector<double *> paramBlockVec;
        paramBlockVec.reserve(so3Meta.NumParameters() + 1);

        AddSo3KnotsData(
                paramBlockVec, splines->GetSo3Spline(Configor::Preference::SO3Spline), so3Meta,
                !MIMUOptOption::IsOptionWith(MimuOpt::OPT_SO3, option)
        );
        paramBlockVec.push_back(bgs[topic]->data());

        this->AddResidualBlock(costFunc, nullptr, paramBlockVec);

        if (!MIMUOptOption::IsOptionWith(MimuOpt::OPT_BG, option)) {
            this->SetParameterBlockConstant(bgs[topic]->data());
        }
    }

    void Estimator::ShowKnotStatus() const {
        for (const auto &[splineAddress, knotInfo]: knotRecoder) {
            std::stringstream stream;
            stream << "spline: " << splineAddress << ", ";
            for (const auto &[knotId, count]: knotInfo) {
                stream << '[' << knotId << ": " << count << "] ";
            }
            spdlog::info("{}", stream.str());
        }
    }

    ceres::ResidualBlockId Estimator::AddAcceBiasPriori(const BiasFilter::StatePack &priori, MimuOpt option) {
        auto costFunc = BiasFactor::Create(priori.state, priori.var);
        costFunc->AddParameterBlock(3);
        costFunc->SetNumResiduals(3);
        auto id = this->AddResidualBlock(costFunc, nullptr, ba->data());

        if (!MIMUOptOption::IsOptionWith(MimuOpt::OPT_BA, option)) {
            this->SetParameterBlockConstant(ba->data());
        }
        return id;
    }

    ceres::ResidualBlockId Estimator::AddGyroBiasPriori(const BiasFilter::StatePack &priori, MimuOpt option) {
        auto costFunc = BiasFactor::Create(priori.state, priori.var);
        costFunc->AddParameterBlock(3);
        costFunc->SetNumResiduals(3);
        auto id = this->AddResidualBlock(costFunc, nullptr, bg->data());

        if (!MIMUOptOption::IsOptionWith(MimuOpt::OPT_BG, option)) {
            this->SetParameterBlockConstant(bg->data());
        }
        return id;
    }

    ceres::ResidualBlockId Estimator::AddGyroBiasPriori(const BiasFilter::StatePack &priori, const std::string &topic, MimuOpt option) {
        auto costFunc = BiasFactor::Create(priori.state, priori.var);
        costFunc->AddParameterBlock(3);
        costFunc->SetNumResiduals(3);
        auto id = this->AddResidualBlock(costFunc, nullptr, bgs[topic]->data());

        if (!MIMUOptOption::IsOptionWith(MimuOpt::OPT_BG, option)) {
            this->SetParameterBlockConstant(bgs[topic]->data());
        }
        return id;
    }

    /**
     * param blocks:
     * [ SO3 | SO3 | SO3 ]
     */
    std::vector<ceres::ResidualBlockId> Estimator::AddSo3SplineTailConstraint(MimuOpt option, double weight) {
        auto &so3Spline = splines->GetSo3Spline(Configor::Preference::SO3Spline);
        std::vector<ceres::ResidualBlockId> idVec;
        for (int j = 0; j < Configor::Prior::SplineOrder - 2; ++j) {
            auto costFunc = So3TailFactor::Create(weight);
            costFunc->AddParameterBlock(4);
            costFunc->AddParameterBlock(4);
            costFunc->AddParameterBlock(4);
            costFunc->SetNumResiduals(3);

            // organize the param block vector
            std::vector<double *> paramBlockVec(3);
            for (int i = 0; i < 3; ++i) {
                paramBlockVec.at(i) = so3Spline.GetKnot(
                        j + i + static_cast<int>(so3Spline.GetKnots().size()) - Configor::Prior::SplineOrder
                ).data();
            }

            auto id = this->AddResidualBlock(costFunc, nullptr, paramBlockVec);
            idVec.push_back(id);

            for (const auto &item: paramBlockVec) { this->SetManifold(item, QUATER_MANIFOLD.get()); }

            if (!MIMUOptOption::IsOptionWith(MimuOpt::OPT_SO3, option)) {
                for (auto &knot: paramBlockVec) { this->SetParameterBlockConstant(knot); }
            }
        }
        return idVec;
    }

    void Estimator::AddRotationConstraint(double time, const Sophus::SO3d &value, MimuOpt option, double weight) {
        if (!splines->TimeInRangeForSo3(time, Configor::Preference::SO3Spline)) {
            // if this frame is not in range
            return;
        }
        // prepare metas for splines
        SplineMetaType so3Meta;
        splines->CalculateSo3SplineMeta(Configor::Preference::SO3Spline, {{time, time}}, so3Meta);

        auto costFunc = So3SplineFactor<Configor::Prior::SplineOrder>::Create(so3Meta, time, value, weight);

        // knots of so3 spline
        for (int i = 0; i < static_cast<int>(so3Meta.NumParameters()); ++i) {
            costFunc->AddParameterBlock(4);
        }

        costFunc->SetNumResiduals(3);

        // organize the param block vector
        std::vector<double *> paramBlockVec;
        paramBlockVec.reserve(so3Meta.NumParameters());

        // knots of so3 spline
        AddSo3KnotsData(
                paramBlockVec, splines->GetSo3Spline(Configor::Preference::SO3Spline), so3Meta,
                !MIMUOptOption::IsOptionWith(MimuOpt::OPT_SO3, option)
        );

        this->AddResidualBlock(costFunc, nullptr, paramBlockVec);
    }
}