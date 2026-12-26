#include "core/state_manager.h"

#include <utility>
#include <yaml-cpp/yaml.h>
#include "core/estimator.h"
#include "spdlog/stopwatch.h"
#include "view/view_util.h"
#include "cereal/types/utility.hpp"

namespace ns_mimu {

    // -------------------
    // static member field
    // -------------------
    std::mutex StateManager::StatesMutex = {};

    StateManager::StateManager(DataManager::Ptr dataMagr, Configor::Ptr configor)
            : dataMagr(std::move(dataMagr)), configor(std::move(configor)), splines(nullptr),
              gravity(std::make_shared<Eigen::Vector3d>(0.0, 0.0, -this->configor->prior.GravityNorm)),
              margInfo(nullptr) {
                for (auto topic : this->configor->dataStream.IMUTopics) {
                    bas[topic.first] = std::make_shared<Eigen::Vector3d>(0.0, 0.0, 0.0);
                    bgs[topic.first] = std::make_shared<Eigen::Vector3d>(0.0, 0.0, 0.0);
                    // Optional sensor bias prior. No inter-IMU extrinsics or timing are loaded.
                    const auto &file=topic.second.Intrinsics;
                    if(!file.empty() && std::filesystem::is_regular_file(file)) {
                        const auto y=YAML::LoadFile(file)["Intrinsics"];
                        if(y && y["GYRO"] && y["GYRO"]["BIAS"]) {
                            const auto b=y["GYRO"]["BIAS"];
                            for(int a=0;a<3;++a)
                                (*bgs.at(topic.first))[a]=b["r"+std::to_string(a)+"c0"].as<double>();
                        }
                    }
                }
              }

    StateManager::Ptr StateManager::Create(const DataManager::Ptr &dataMagr, const Configor::Ptr &configor) {
        return std::make_shared<StateManager>(dataMagr, configor);
    }

    void StateManager::Run() {
        spdlog::info("'StateManager::Run' has been booted, thread id: {}.", MIMU_TO_STR(std::this_thread::get_id()));

        ros::Rate rate(configor->preference.IncrementalOptRate);

        while (ros::ok()) {
        
            auto status = MIMUStatus::GetStatusPackSafely();

            if (MIMUStatus::IsWith(MIMUStatus::StateManager::Status::ShouldQuit, status.StateMagr)) {
                spdlog::warn("'StateManager::Run' quits normally.");
                break;
            }

            if (!MIMUStatus::IsWith(MIMUStatus::StateManager::Status::HasInitialized, status.StateMagr)) {
                // if this system has not been initialized
                if (MIMUStatus::IsWith(MIMUStatus::DataManager::Status::IMUArrayForInitIsReady, status.DataMagr)) {
                    // if this system is ready for initialization
                    {
                        // 'StateManager' has known this message
                        LOCK_MIMU_STATUS
                        MIMUStatus::DataManager::CurStatus ^= MIMUStatus::DataManager::Status::IMUArrayForInitIsReady;
                    }
                    spdlog::stopwatch sw;

                    auto valid = PerformInitialization();
                    if (valid) { spdlog::info("total time elapsed in initialization: {} (s).", sw); }
                } else {
                    spdlog::info("waiting for enough imu data to perform initialization...");
                }
             
            } else {
                spdlog::stopwatch sw;
                // perform incremental optimization
                auto valid = IncrementalOptimization(status);
                if (valid) {
                    spdlog::info("total time elapsed in current incremental optimization: {} (s).", sw);
                }

            }

            rate.sleep();
            // The main ROS thread receives messages while the solver runs.
        }
    }

    bool StateManager::PerformInitialization() {

        if (dataMagr->GetIMUSeqEndTimeSafely() < 4.95) return false;
        double sTimeRef = dataMagr->GetIMUStartTimeSafely(configor->dataStream.ReferIMU);
        double eTimeRef = dataMagr->GetIMUEndTimeSafely(configor->dataStream.ReferIMU);

        auto refIMUDataSeq = dataMagr->ExtractIMUDataPieceSafely(sTimeRef, eTimeRef, configor->dataStream.ReferIMU);

        // ----------------
        // static condition
        // ----------------
        if (refIMUDataSeq.empty()) { return false; }
        auto [acceMean, acceVar] = DataManager::AcceMeanVar(refIMUDataSeq);
        bool stationary = std::abs(acceMean.norm() - configor->prior.GravityNorm) < 0.01
                          && acceVar.diagonal().norm() < 0.01;
        if (stationary) {
            spdlog::warn(
                    "Motion excitation is insufficient!!! Gravity-removed acceleration average: {:.6f}, variance: {:.6f}"
                    ", try to move fast!!!", std::abs(acceMean.norm() - configor->prior.GravityNorm),
                    acceVar.diagonal().norm()
            );
            return false;
        }

        // extack ref and nonref imu data
        std::map<std::string, std::list<IMUFrame::Ptr>> nonRefIMUDataSeqs, allIMUDataSeqs;
        allIMUDataSeqs[configor->dataStream.ReferIMU] = refIMUDataSeq;
        for (auto topic : configor->dataStream.NonRefIMUTopicNames) {
            auto imuDataSeq = dataMagr->ExtractIMUDataPieceSafely(sTimeRef, eTimeRef, topic);
            nonRefIMUDataSeqs[topic] = imuDataSeq;
            allIMUDataSeqs[topic] = imuDataSeq;
        }
        
        // Wait for overlapping samples from the reference and secondary IMUs.
        // A single reference IMU is also a valid odometry baseline.
        double sTime = sTimeRef, eTime = eTimeRef;
        for (const auto topic: configor->dataStream.NonRefIMUTopicNames) {
            if (nonRefIMUDataSeqs.at(topic).empty()) { return false; }
            double sTimeTmp = nonRefIMUDataSeqs[topic].front()->GetTimestamp();
            double eTimeTmp = nonRefIMUDataSeqs[topic].back()->GetTimestamp();

            sTime = std::max(sTimeTmp, sTime);
            eTime = std::min(eTimeTmp, eTime);
        }

        if (eTime - sTime < 1.0) return false;
        // create splines
        splines = CreateSplines(sTime, eTime);

        // init filters
        InitializeGyroBiasFilters(sTime);
    
        // step 1: using the reference to recover the rough so3 spline
        auto estimator = Estimator::Create(configor, splines, gravity, bas, bgs);
        for (const auto &frame: refIMUDataSeq) {
            estimator->AddGyroMeasurementWithConstBias(frame, configor->dataStream.ReferIMU, MimuOpt::OPT_SO3, configor->prior.GyroWeight);
        }

        // make this problem fun rank
        estimator->SetParameterBlockConstant(
                splines->GetSo3Spline(Configor::Preference::SO3Spline).KnotsFront().data()
        );

        auto sum = estimator->Solve(Estimator::DefaultSolverOptions(1, Configor::Preference::DEBUG_MODE, false));

        spdlog::info("here is the summary of 'InitializeSO3Spline':\n{}\n", sum.BriefReport());


        // step 2: initialize the extrinsic rotations and time offsets
        auto optOption = MimuOpt::OPT_SO3_BiToBr;
        if (configor->preference.OptTemporalParams) { optOption |= MimuOpt::OPT_TIME_OFFSET_BiToBr; }
        estimator = Estimator::Create(configor, splines, gravity, bas, bgs);
        // add ref imu gyro res
        for (const auto &frame: refIMUDataSeq) {
            estimator->AddGyroMeasurement(frame, configor->dataStream.ReferIMU, optOption, configor->prior.GyroWeight);
        }
        // add non-ref imu gyro res
        for (const auto &[topic, mes]: nonRefIMUDataSeqs) {
            for (const auto &item: mes) {
                estimator->AddGyroMeasurement(item, topic, optOption, configor->prior.GyroWeight);
            }
        }
        // set ref IMU to constant
        auto refIMUTopic = configor->dataStream.ReferIMU;
        estimator->SetParameterBlockConstant(configor->dataStream.CalibParam.SO3_IjToIr[refIMUTopic]->data());
        estimator->SetParameterBlockConstant(configor->dataStream.CalibParam.TIME_OFFSET_IjToIr[refIMUTopic].get());
        
        sum = estimator->Solve(Estimator::DefaultSolverOptions(1, Configor::Preference::DEBUG_MODE, false));
        spdlog::info("here is the summary:\n{}\n", sum.BriefReport());

        // step 3 refine 
        // Estimate differential gyro biases. A finite prior constrains the common
        // mode which cannot be distinguished from angular velocity by gyros alone.
        optOption = MimuOpt::OPT_SO3 | MimuOpt::OPT_BG | MimuOpt::OPT_SO3_BiToBr;
        if (configor->preference.OptTemporalParams) { optOption |= MimuOpt::OPT_TIME_OFFSET_BiToBr; }
        estimator = Estimator::Create(configor, splines, gravity, bas, bgs);
        
        for (const auto &frame: refIMUDataSeq) {
            estimator->AddGyroMeasurement(frame, configor->dataStream.ReferIMU, optOption, configor->prior.GyroWeight);
        }

        // add non-ref imu gyro res
        for (const auto &[topic, mes]: nonRefIMUDataSeqs) {
            for (const auto &item: mes) {
                estimator->AddGyroMeasurement(item, topic, optOption, configor->prior.GyroWeight);
            }
        }

        // make this problem fun rank
        estimator->SetParameterBlockConstant(
                splines->GetSo3Spline(Configor::Preference::SO3Spline).KnotsFront().data()
        );

        estimator->SetParameterBlockConstant(configor->dataStream.CalibParam.SO3_IjToIr[refIMUTopic]->data());
        estimator->SetParameterBlockConstant(configor->dataStream.CalibParam.TIME_OFFSET_IjToIr[refIMUTopic].get());
        
        for (const auto& it : bgsFilters)
            estimator->AddGyroBiasPriori(it.second->Prediction(eTime), it.first, optOption);

        // add a tail constraint to handle the poor observability of the last knot
        auto so3TailIdVec = estimator->AddSo3SplineTailConstraint(optOption, 1000.0);

        sum = estimator->Solve(Estimator::DefaultSolverOptions(1, Configor::Preference::DEBUG_MODE, false));

        spdlog::info("here is the summary:\n{}\n", sum.BriefReport());
        ShowCalibParamStatus();
        
        // ------------------
        // update bias filter
        // ------------------
        UpdateGyroBiasFilters(estimator, eTime);
        
        spdlog::stopwatch sw4;
        // attention: we need perform marginalization after state alignment,
        // as the old states would be stored in the 'MarginalizationInfo'
        
        // remove linear extrapolation factor as they are not come from real-sensor measurements
        for (const auto &id: so3TailIdVec) { estimator->RemoveResidualBlock(id); }
        // marg older points
        MarginalizationInInit(estimator);
        spdlog::info("marginalization in initialization time elapsed: {} (s)", sw4);

        // step 4 initial gravity and extrinsic translation (optional)
        // assign the gravity roughly, f = a - g, g = a - f
        Eigen::Vector3d firRefAcce = refIMUDataSeq.front()->GetAcce();
        *gravity = -firRefAcce.normalized() * configor->prior.GravityNorm;
        estimator = Estimator::Create(configor, splines, gravity, bas, bgs);
        optOption = MimuOpt::OPT_GRAVITY | MimuOpt::OPT_POS_BiInBr;

        const auto &so3Spline = splines->GetSo3Spline(Configor::Preference::SO3Spline);
        const auto &scaleSpline = splines->GetRdSpline(Configor::Preference::AccSpline);

        // we throw the head and tail data as the rotations from the fitted SO3 Spline in that range are poor
        const double st = std::max(so3Spline.MinTime(), scaleSpline.MinTime()) + configor->preference.TimeOffsetPadding;
        const double et = std::min(so3Spline.MaxTime(), scaleSpline.MaxTime()) - configor->preference.TimeOffsetPadding;

        constexpr double dt = 0.1;
        std::vector<Eigen::Vector3d> linVelSeq(std::floor((et - st) / dt), Eigen::Vector3d::Zero());
        // we throw the head and tail data as the rotations from the fitted SO3 Spline in that range are poor
        for (int i = 0; i < static_cast<int>(linVelSeq.size()) - 1; ++i) {
            int sIdx = i, eIdx = i + 1;
            double sTime = sIdx * dt + st, eTime = eIdx * dt + st;
            Eigen::Vector3d *sVel = &linVelSeq.at(sIdx), *eVel = &linVelSeq.at(eIdx);
            for (const auto config: configor->dataStream.IMUTopics) {
                auto topic = config.first;
                double timeOffset = *configor->dataStream.CalibParam.TIME_OFFSET_IjToIr[topic];
                // extract data by considering the initialized time offsets
                auto [sIter, eIter] = dataMagr->ExtractIMUDataPiece(sTime - timeOffset, eTime - timeOffset, topic);
                                        
                // vector and matrix sequence for integration
                std::vector<std::pair<double, Eigen::Vector3d>> bVecSeq;
                std::vector<std::pair<double, Eigen::Matrix3d>> AMatSeq;

                auto SO3_BiToBr = *configor->dataStream.CalibParam.SO3_IjToIr[topic];

                for (auto iter = sIter; iter != eIter; ++iter) {
                    const auto &frame = *iter;
                    double curTime = frame->GetTimestamp() + timeOffset;

                    if (!splines->TimeInRangeForSo3(curTime, Configor::Preference::SO3Spline)) { continue; }

                    auto SO3_BrToBr0 = so3Spline.Evaluate(curTime);

                    // angular velocity in world
                    auto SO3_VEL_BrToBr0InBr0 = SO3_BrToBr0 * so3Spline.VelocityBody(curTime);
                    Eigen::Matrix3d SO3_VEL_MAT = Sophus::SO3d::hat(SO3_VEL_BrToBr0InBr0);

                    // angular acceleration in world
                    auto SO3_ACCE_BrToBr0InBr0 = SO3_BrToBr0 * so3Spline.AccelerationBody(curTime);
                    Eigen::Matrix3d SO3_ACCE_MAT = Sophus::SO3d::hat(SO3_ACCE_BrToBr0InBr0);

                    // store
                    bVecSeq.emplace_back(curTime, SO3_BrToBr0 * SO3_BiToBr * frame->GetAcce());
                    AMatSeq.emplace_back(curTime, (SO3_ACCE_MAT + SO3_VEL_MAT * SO3_VEL_MAT) * SO3_BrToBr0.matrix());
                }

                // integration
                Eigen::Vector3d bVec = TrapIntegrationOnce(bVecSeq);
                Eigen::Matrix3d AMat = TrapIntegrationOnce(AMatSeq);
                estimator->AddVelIntegration(
                        topic, bVec, AMat, sVel, eVel, eTime - sTime, optOption, 1.0);
            }
        }

        estimator->SetParameterBlockConstant(configor->dataStream.CalibParam.POS_IjInIr[refIMUTopic]->data());
        sum = estimator->Solve(Estimator::DefaultSolverOptions(1, Configor::Preference::DEBUG_MODE, false));

        spdlog::info("here is the summary:\n{}\n", sum.BriefReport());
        RefineLeverArms(eTime);
        ShowCalibParamStatus();
        
        LOCK_MIMU_STATUS
        MIMUStatus::StateManager::CurStatus |= MIMUStatus::StateManager::Status::HasInitialized;
        MIMUStatus::StateManager::CurStatus |= MIMUStatus::StateManager::Status::NewStateNeedToDraw;
        MIMUStatus::StateManager::CurStatus |= MIMUStatus::StateManager::Status::NewStateNeedToPublish;
        MIMUStatus::StateManager::ValidStateEndTime = eTime;

        return true;
    }

    StateManager::SplineBundleType::Ptr StateManager::CreateSplines(double sTime, double eTime) const {
        // create four splines
        auto so3SplineInfo = ns_ctraj::SplineInfo(
                Configor::Preference::SO3Spline, ns_ctraj::SplineType::So3Spline,
                sTime, eTime, configor->prior.SO3SplineKnotDist
        );
        auto accSplineInfo = ns_ctraj::SplineInfo(
                Configor::Preference::AccSpline, ns_ctraj::SplineType::RdSpline,
                sTime, eTime, configor->prior.AccSplineKnotDist
        );
        return SplineBundleType::Create({so3SplineInfo, accSplineInfo});
    }


    void StateManager::InitializeSO3Spline(const std::list<IMUFrame::Ptr> &imuData) {
        // add gyro factors and fit so3 spline
        auto estimator = Estimator::Create(configor, splines, gravity, bas, bgs);
        for (const auto &frame: imuData) {
            estimator->AddGyroMeasurementWithConstBias(frame, MimuOpt::OPT_SO3, configor->prior.GyroWeight);
        }

        // make this problem fun rank
        estimator->SetParameterBlockConstant(
                splines->GetSo3Spline(Configor::Preference::SO3Spline).KnotsFront().data()
        );

        auto sum = estimator->Solve(Estimator::DefaultSolverOptions(1, Configor::Preference::DEBUG_MODE, false));

        if (Configor::Preference::DEBUG_MODE) {
            spdlog::info("here is the summary of 'InitializeSO3Spline':\n{}\n", sum.BriefReport());
        }
    }

    void StateManager::InitializeGyroBiasFilters(double sTime) {
        // for each imu
        for (const auto config: configor->dataStream.IMUTopics) {
            
            // --------------
            // gyroscope bias
            // --------------
            // Initial gyro bias standard deviation is 0.003 rad/s.
            auto topic = config.first;
            BiasFilter::StatePack initState(
                    sTime, *bgs[topic], Eigen::Vector3d::Constant(0.003 * 0.003)
            );
            bgsFilters[topic] = BiasFilter::Create(initState, configor->prior.GyroBiasRandomWalk);
            spdlog::info("initial state of bg filter: {}", MIMU_TO_STR(bgsFilters[topic]->GetCurState()));
        }
    }


    void StateManager::MarginalizationInInit(const Estimator::Ptr &estimator) {
        // perform marginalization
        auto &so3Spline = splines->GetSo3Spline(Configor::Preference::SO3Spline);
        int so3KnotSize = static_cast<int>(so3Spline.GetKnots().size());

        const int keepCountPlusOne = std::max(2*Configor::Prior::SplineOrder,
            Configor::Prior::SplineOrder+2+static_cast<int>(std::ceil(
                2*configor->preference.TimeOffsetPadding/configor->prior.SO3SplineKnotDist)));
        std::set<double *> margParBlocks;
        // std::set<double *> margParBlocks{gravity->data()};
        /**
         * example, order: 3, knot size: 9, knots from '0'-th to '8'-th
         * | start time for data piece                | end time for data piece
         * [  (O)   (O)   (O)   (O)   (O)   (O)   (O)   (O)   (O) ]
         *     |-----------------|                       | max time for order-4 spline
         *              | the knots which would be marginalized, i.e., from '0'-th to '(kSize - 2 * order)'-th
         *                                                       i.e., from '0'-th to '3'-th
         *  In this way, there would be 5 kept knots.
         */
        for (int i = 0; i < so3KnotSize; ++i) {
            if (i <= so3KnotSize - keepCountPlusOne) {
                margParBlocks.insert(so3Spline.GetKnot(i).data());
            } else {
                lastKeepSo3KnotAdd.insert({i, so3Spline.GetKnot(i).data()});
            }
        }

        if (Configor::Preference::DEBUG_MODE) {
            spdlog::info("rotation knots: {}", so3KnotSize);
            spdlog::info(
                    "marginalize rotation knots from 0-th to {}-th", so3KnotSize - keepCountPlusOne
            );
            spdlog::info(
                    "marSO3knot size and {} lastKeepSo3KnotAdd size: {}", margParBlocks.size(), lastKeepSo3KnotAdd.size()
            );
        }

        margInfo = ns_ctraj::MarginalizationInfo::Create(estimator.get(), margParBlocks, {}, 1);
    }

    // --------------------------------
    //    top: initialization
    // --------------------------------
    // bottom: incremental optimization
    // --------------------------------

    void StateManager::PreOptimization(const std::map<std::string, std::list<IMUFrame::Ptr>> &imuDataSeqs) {
        auto estimator = Estimator::Create(configor, splines, gravity, bas, bgs);

        // --------------------------
        // optimize rotation b-spline
        // --------------------------
        MimuOpt option = MimuOpt::OPT_SO3;
 
        for (const auto &[topic, mes]: imuDataSeqs) {
            for(const auto &frame: mes) {
                estimator->AddGyroMeasurement(frame, topic, option, configor->prior.GyroWeight);
            }
        }

        // maintain observability of the last few control points
        estimator->AddSo3SplineTailConstraint(MimuOpt::OPT_SO3, 1000.0);

        // solving
        auto sum = estimator->Solve(Estimator::DefaultSolverOptions(1, Configor::Preference::DEBUG_MODE, false));

        spdlog::info("here is the summary of 'pre optimization':\n{}\n", sum.BriefReport());

        // ns_ctraj::MarginalizationFactor::AddToProblem(estimator.get(), margInfo, 1.0);

    }

    bool StateManager::IncrementalOptimization(const MIMUStatus::StatusPack &status) {
        
        // set start time as the end time of last optimization
        const double sTime = status.ValidStateEndTime, eTime = dataMagr->GetIMUSeqEndTimeSafely();
        if (eTime - sTime + 1e-6 < 1.0 / configor->preference.IncrementalOptRate) { return false; }
        // if (eTime - sTime < 30) { return false; }

        spdlog::info(
                "'incremental optimization': start time: {:.6f}, end time: {:.6f}, duration: {:.6f}",
                sTime, eTime, eTime - sTime
        );

        // ------------
        // extract data
        // ------------
        std::map<std::string, std::list<IMUFrame::Ptr>> IMUDataSeqs;
        for (auto config : configor->dataStream.IMUTopics) {
            auto topic = config.first;
            // Wait for spline support across the full temporal search interval.
            // Each secondary sample is consumed exactly once, one padding interval late.
            const double lag = (topic != configor->dataStream.ReferIMU && configor->preference.OptTemporalParams)
                               ? configor->preference.TimeOffsetPadding : 0.0;
            IMUDataSeqs[topic] = dataMagr->ExtractIMUDataPieceSafely(sTime-lag, eTime-lag, topic);
        }

        // --------------
        // quit condition
        // --------------
        const double dt = eTime - sTime;
        auto imuData = IMUDataSeqs[configor->dataStream.ReferIMU];
        const double imuFreq = static_cast<double>(imuData.size()) / dt;

        if (imuFreq < 50) {
            LOCK_MIMU_STATUS
            MIMUStatus::StateManager::CurStatus |= MIMUStatus::StateManager::Status::ShouldQuit;
            return false;
        }

        // ----------------
        // static condition
        // ----------------
        LOCK_STATES
        auto &so3Spline = splines->GetSo3Spline(Configor::Preference::SO3Spline);

        // A quiet 20 ms interval is still valid gyro data. Excitation is
        // checked at initialization, not used as an end-of-stream signal.

        // --------------
        // extend splines
        // --------------
        int so3KnotOldSize = static_cast<int>(so3Spline.GetKnots().size());

        if (Configor::Preference::DEBUG_MODE) { ShowSplineStatus(); }

        // ------------------
        // flat extrapolation
        // ------------------
        ns_ctraj::SplineBundle<Configor::Prior::SplineOrder>::ExtendKnotsTo(
                so3Spline, eTime + 1E-6, so3Spline.GetKnots().back()
        );

        // --------------------
        // linear extrapolation
        // --------------------
        LinearExtendKnotTo(so3Spline, eTime + 1E-6);

        // obtain the updated address
        std::map<double *, double *> updatedLastKeepKnotAdd;
        for (const auto &[idx, add]: lastKeepSo3KnotAdd) {
            updatedLastKeepKnotAdd.insert({add, so3Spline.GetKnot(idx).data()});
        }
        margInfo->ShiftKeepParBlockAddress(updatedLastKeepKnotAdd);

        // ------------------------
        // incremental optimization
        // ------------------------
        // the pre optimmization is not need after initialization
        // PreOptimization(IMUDataSeqs);

        // add gyro factors and fit so3 spline
        auto estimator = Estimator::Create(configor, splines, gravity, bas, bgs);

        // marginalization factor
        ns_ctraj::MarginalizationFactor::AddToProblem(estimator.get(), margInfo, 1.0);

        // optimization options for three kinds of factors
        // MimuOpt option = MimuOpt::OPT_SO3;
        // MimuOpt option = MimuOpt::OPT_SO3 | MimuOpt::OPT_BG;
        MimuOpt option = MimuOpt::OPT_SO3 | MimuOpt::OPT_BG | MimuOpt::OPT_SO3_BiToBr;
        if (configor->preference.OptTemporalParams) { option |= MimuOpt::OPT_TIME_OFFSET_BiToBr; }
 
        for (const auto &[topic, mes]: IMUDataSeqs) {
            for(const auto &frame: mes) {
                estimator->AddGyroMeasurement(frame, topic, option, configor->prior.GyroWeight);
            }
        }

        std::map<std::string, ceres::ResidualBlockId> bgPriorIds;
        for (const auto &[topic, mes]: IMUDataSeqs) {
            auto bgPrioriId = estimator->AddGyroBiasPriori(bgsFilters[topic]->Prediction(eTime), topic, option);
            bgPriorIds[topic] = bgPrioriId;
        }

        auto refIMUTopic = configor->dataStream.ReferIMU;
        estimator->SetParameterBlockConstant(configor->dataStream.CalibParam.SO3_IjToIr[refIMUTopic]->data());
        estimator->SetParameterBlockConstant(configor->dataStream.CalibParam.TIME_OFFSET_IjToIr[refIMUTopic].get());

        // ---------------------------------------------------
        // handle the poor observability of the last few knots
        // ---------------------------------------------------
        auto so3TailIdVec = estimator->AddSo3SplineTailConstraint(option, 1000.0);

        auto sum = estimator->Solve(Estimator::DefaultSolverOptions(1, Configor::Preference::DEBUG_MODE, false));
        spdlog::info("here is the summary of 'IncrementalOptimization':\n{}", sum.BriefReport());
 
        if (std::floor(sTime/5.0) < std::floor(eTime/5.0)) RefineLeverArms(eTime);
        ShowCalibParamStatus();
        // ------------------
        // update bias filter
        // ------------------
        UpdateGyroBiasFilters(estimator, eTime);

        // -----------------------
        // perform marginalization
        // -----------------------
        int so3KnotSize = static_cast<int>(so3Spline.GetKnots().size());
        const int keepCountPlusOne = std::max(2*Configor::Prior::SplineOrder,
            Configor::Prior::SplineOrder+2+static_cast<int>(std::ceil(
                2*configor->preference.TimeOffsetPadding/configor->prior.SO3SplineKnotDist)));
        std::set<double *> margParBlocks;

        lastKeepSo3KnotAdd.clear();
        /**
         * example, order: 3
         *                 |-------> the knots which would be marginalized this time
         * [  (O)   (O)   (O)   (O)   (O) ... ]
         *     |-----| the knots which had been marginalized last time.
         */
        for (int i = std::max(0, so3KnotOldSize - keepCountPlusOne + 1); i < so3KnotSize; ++i) {
            if (i <= so3KnotSize - keepCountPlusOne) {
                margParBlocks.insert(so3Spline.GetKnot(i).data());
            } else {
                lastKeepSo3KnotAdd.insert({i, so3Spline.GetKnot(i).data()});
            }
        }

        if (Configor::Preference::DEBUG_MODE) {
            spdlog::info("opti. rotation knots: {}", so3KnotSize);
            spdlog::info(
                    "marginalize rotation knots from 0-th to {}-th", so3KnotSize - keepCountPlusOne
            );
            spdlog::info(
                    "marSO3knot size and {} lastKeepSo3KnotAdd size: {}", margParBlocks.size(), lastKeepSo3KnotAdd.size()
            );
        }

        // remove bias prior factors before perform 'Marginalization', i.e., remove the prior info for bias
        // as they are treated as random walk process, not constants. In other words, their prior in the next optimization
        // is from the filter, not the marginalization factor
        for (const auto &[topic, bgPrioriId]: bgPriorIds) {
            estimator->RemoveResidualBlock(bgPrioriId);
        }

        // remove linear extrapolation factor as they are not come from real-sensor measurements
        for (const auto &id: so3TailIdVec) { estimator->RemoveResidualBlock(id); }

        margInfo = ns_ctraj::MarginalizationInfo::Create(estimator.get(), margParBlocks, {}, 1);
        
       
        LOCK_MIMU_STATUS
        MIMUStatus::StateManager::CurStatus |= MIMUStatus::StateManager::Status::NewStateNeedToDraw;
        MIMUStatus::StateManager::CurStatus |= MIMUStatus::StateManager::Status::NewStateNeedToPublish;
        MIMUStatus::StateManager::ValidStateEndTime = eTime;

        return true;
    }


    std::optional<StateManager::StatePack> StateManager::GetStatePackSafely(double t) const {
        LOCK_STATES
        if (splines == nullptr) { return {}; }

        auto &so3Spline = splines->GetSo3Spline(Configor::Preference::SO3Spline);
        if (!splines->TimeInRange(t, so3Spline)) { return {}; }

        StatePack pack;
        pack.timestamp = t;

        pack.gravity = *gravity;
        pack.SO3_CurToRef = so3Spline.Evaluate(t);

        return pack;
    }

    std::vector<std::optional<StateManager::StatePack>>
    StateManager::GetStatePackSafely(const std::vector<double> &times) const {
        std::vector<std::optional<StateManager::StatePack>> packs(times.size());
        LOCK_STATES
        if (splines == nullptr) { return packs; }
        auto &so3Spline = splines->GetSo3Spline(Configor::Preference::SO3Spline);

        for (int i = 0; i < static_cast<int>(times.size()); ++i) {
            double t = times.at(i);
            if (!splines->TimeInRange(t, so3Spline)) {
                packs.at(i) = {};
            } else {
                StatePack pack;
                pack.timestamp = t;

                pack.gravity = *gravity;
                pack.SO3_CurToRef = so3Spline.Evaluate(t);

                packs.at(i) = pack;
            }
        }
        return packs;
    }

    const StateManager::SplineBundleType::Ptr &StateManager::GetSplines() const {
        return splines;
    }

    const BiasFilter::Ptr &StateManager::GetBgFilter(const std::string &topic) const {
        return bgsFilters.at(topic);
    }

    void StateManager::ShowSplineStatus() const {
        auto &so3Spline = splines->GetSo3Spline(Configor::Preference::SO3Spline);
        auto &accSpline = splines->GetRdSpline(Configor::Preference::AccSpline);
        spdlog::info(
                "[Rotation Spline] min: '{:.6f}', max: '{:.6f}', dt: '{:.6f}', size: '{}'",
                so3Spline.MinTime(), so3Spline.MaxTime(), so3Spline.GetTimeInterval(), so3Spline.GetKnots().size()
        );
        spdlog::info(
                "[Acceleration Spline] min: '{:.6f}', max: '{:.6f}', dt: '{:.6f}', size: '{}'",
                accSpline.MinTime(), accSpline.MaxTime(), accSpline.GetTimeInterval(), accSpline.GetKnots().size()
        );
    }

    void StateManager::ShowCalibParamStatus() const {
       for (auto config : configor->dataStream.IMUTopics) {
            auto topic = config.first;
            auto rot = configor->dataStream.CalibParam.SO3_IjToIr[topic]->unit_quaternion();
            auto euler = m2att(configor->dataStream.CalibParam.SO3_IjToIr[topic]->matrix());
            euler = euler*180.0/M_PI;
            auto pos = *configor->dataStream.CalibParam.POS_IjInIr.at(topic);
            auto curbg = *bgs.at(topic);
            spdlog::info(
                "[Rotion Extrinsic at '{}'] q_x: '{:.6f}', q_y: '{:.6f}', q_z: '{:.6f}', q_w: '{}'",
                topic, rot.x(), rot.y(), rot.z(), rot.w());
            spdlog::info(
                "[Euler Rotion Extrinsic at '{}'] Roll: '{:.6f}', Pitch: '{:.6f}', Yaw: '{:.6f}'",
                topic, euler(0), euler(1), euler(2));
            spdlog::info(
                "[Translation Extrinsic at '{}'] p_x: '{:.6f}', p_y: '{:.6f}', p_z: '{:.6f}",
                topic, pos(0), pos(1), pos(2));
            spdlog::info(
                "[Time Offset at '{}'] Offset: '{:.6f}'",
                topic, *configor->dataStream.CalibParam.TIME_OFFSET_IjToIr[topic]);
            spdlog::info(
                "[IMU Gyro Bias at '{}'] bg_x: '{:.6f}', bg_y: '{:.6f}', bg_z: '{:.6f}'",
                topic, curbg(0), curbg(1), curbg(2));
        }
    }


    void StateManager::UpdateGyroBiasFilters(const Estimator::Ptr &estimator, double eTime) {
        // extract cov info from estimator is quite time-consuming 
        // todo
        // for (const auto config: configor->dataStream.IMUTopics) {
        //     auto topic = config.first;
        //     auto bgCovOpt = ObtainVarMatFromEstimator<3, 3>({bgs[topic]->data(), bgs[topic]->data()}, estimator);
        //     if (bgCovOpt != std::nullopt) {
        //         Eigen::Vector3d bgCov = bgCovOpt->diagonal();
        //         // bgsFilters[topic]->UpdateByEstimator(BiasFilter::StatePack(eTime, *bgs[topic], bgCov));
        //     }
        // }

        // employ empirical values for random walk to ensure real-time performance
        for (const auto config: configor->dataStream.IMUTopics) {
            auto topic = config.first;
            if (1) {
                bgsFilters[topic]->UpdateByEstimator(BiasFilter::StatePack(eTime, *bgs[topic], Eigen::Vector3d::Constant(1.0e-8)));
            }
        }
    }

    void StateManager::LinearExtendKnotTo(SplineBundleType::RdSplineType &spline, double t) {
        Eigen::Vector3d delta = spline.GetKnots().back() - spline.GetKnots().at(spline.GetKnots().size() - 2);
        while ((spline.GetKnots().size() < SplineBundleType::N) || (spline.MaxTime() < t)) {
            spline.KnotsPushBack(spline.GetKnots().back() + delta);
        }
    }

    void StateManager::LinearExtendKnotTo(SplineBundleType::So3SplineType &spline, double t) {
        Sophus::SO3d delta =
                spline.GetKnots().at(spline.GetKnots().size() - 2).inverse() * spline.GetKnots().back();
        while ((spline.GetKnots().size() < SplineBundleType::N) || (spline.MaxTime() < t)) {
            spline.KnotsPushBack(spline.GetKnots().back() * delta);
        }
    }

    StateManager::StatePack::StatePack(double timestamp, const Sophus::SO3d &so3CurToRef, Eigen::Vector3d gravity)
            : timestamp(timestamp), SO3_CurToRef(so3CurToRef), gravity(std::move(gravity)) {}

    StateManager::StatePack::StatePack() = default;
}