#ifndef MIMU_IMU_GYRO_FACTOR_HPP
#define MIMU_IMU_GYRO_FACTOR_HPP

#include <utility>
#include "ctraj/utils/eigen_utils.hpp"
#include "ctraj/utils/sophus_utils.hpp"
#include "sensor/imu.h"

namespace ns_mimu {
    template<int Order>
    struct IMUGyroFactor {
    public:
        using SplineMetaType = ns_ctraj::SplineMeta<Configor::Prior::SplineOrder>;

    private:
        SplineMetaType so3Meta;
        IMUFrame::Ptr frame;

        double weight;
        double so3DtInv;

    
    public:
        IMUGyroFactor(const SplineMetaType &so3Meta, IMUFrame::Ptr imuFrame,
                      double weight)
                : so3Meta(std::move(so3Meta)), frame(std::move(imuFrame)), weight(weight), so3DtInv(1.0 / so3Meta.segments.front().dt) {
        }

        static auto
        Create(const SplineMetaType &so3Meta, const IMUFrame::Ptr &frame, double weight) {
            return new ceres::DynamicAutoDiffCostFunction<IMUGyroFactor>(
                    new IMUGyroFactor(so3Meta, frame, weight)
            );
        }

        static std::size_t TypeHashCode() {
            return typeid(IMUGyroFactor).hash_code();
        }

    public:
        /**
         * param blocks:
         * [ SO3 | ... | SO3 | BG | SO3_IjToIr | TIME_OFFSET_IjToIr_OFFSET ]
         */
        template<class T>
        bool operator()(T const *const *sKnots, T *sResiduals) const {

            std::size_t SO3_OFFSET, BG_OFFSET;
            std::size_t SO3_IjToIr_OFFSET, TIME_OFFSET_IjToIr_OFFSET;

             // array offset
            std::pair<std::size_t, T> so3IU;

            BG_OFFSET = so3Meta.NumParameters();
            SO3_IjToIr_OFFSET = BG_OFFSET + 1;
            TIME_OFFSET_IjToIr_OFFSET = SO3_IjToIr_OFFSET + 1;

            T TIME_OFFSET_BiToBr = sKnots[TIME_OFFSET_IjToIr_OFFSET][0];
            auto timeByBr = frame->GetTimestamp() + TIME_OFFSET_BiToBr;

            // compute knots indexes
            so3Meta.template ComputeSplineIndex(timeByBr, so3IU.first, so3IU.second);
            // compute knots offset in 'parBlocks'
            SO3_OFFSET = so3IU.first;

            Sophus::SO3<T> SO3_BrToBr0;
            Sophus::SO3Tangent<T> ANG_VEL_CurToRefInCur;
            // ns_ctraj::CeresSplineHelper<Order>::template EvaluateLie<T, Sophus::SO3>(
            //         sKnots + SO3_OFFSET, so3IU.second, so3DtInv, &SO3_BrToBr0, &ANG_VEL_CurToRefInCur
            // );
            ns_ctraj::CeresSplineHelperJet<T, Order>::template EvaluateLie(
                    sKnots + SO3_OFFSET, so3IU.second, so3DtInv, &SO3_BrToBr0, &ANG_VEL_CurToRefInCur
            );

            Eigen::Map<const Eigen::Vector3<T>> gyroBias(sKnots[BG_OFFSET]);
            Eigen::Map<Sophus::SO3<T> const> const SO3_BiToBr(sKnots[SO3_IjToIr_OFFSET]);

            Sophus::SO3<T> SO3_BiToBr0 = SO3_BrToBr0 * SO3_BiToBr;
            Sophus::SO3Tangent<T> SO3_VEL_BrToBr0InBr0 = SO3_BrToBr0 * ANG_VEL_CurToRefInCur;

            Eigen::Vector3<T> pred =
                    (SO3_BiToBr0.inverse() * SO3_VEL_BrToBr0InBr0).eval() + gyroBias;

            Eigen::Map<Eigen::Vector3<T>> residuals(sResiduals);
            residuals = pred - frame->GetGyro().cast<T>();
            residuals = T(weight) * residuals;

            return true;
        }

    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    };

    template<int Order>
    struct IMUGyroFactorWithConstBias {
    public:
        using SplineMetaType = ns_ctraj::SplineMeta<Configor::Prior::SplineOrder>;

    private:
        IMUFrame::Ptr frame;

        double weight;
        double so3DtInv;

        // array offset
        std::pair<std::size_t, double> so3IU;
        std::size_t SO3_OFFSET, BG_OFFSET;

    public:
        IMUGyroFactorWithConstBias(const SplineMetaType &so3Meta, IMUFrame::Ptr imuFrame, double weight)
                : frame(std::move(imuFrame)), weight(weight), so3DtInv(1.0 / so3Meta.segments.front().dt) {
            // compute knots indexes
            so3Meta.template ComputeSplineIndex(frame->GetTimestamp(), so3IU.first, so3IU.second);

            // compute knots offset in 'parBlocks'
            SO3_OFFSET = so3IU.first;
            BG_OFFSET = so3Meta.NumParameters();
        }

        static auto
        Create(const SplineMetaType &so3Meta, const IMUFrame::Ptr &frame, double weight) {
            return new ceres::DynamicAutoDiffCostFunction<IMUGyroFactorWithConstBias>(
                    new IMUGyroFactorWithConstBias(so3Meta, frame, weight)
            );
        }

        static std::size_t TypeHashCode() {
            return typeid(IMUGyroFactorWithConstBias).hash_code();
        }

    public:
        /**
         * param blocks:
         * [ SO3 | ... | SO3 | BG ]
         */
        template<class T>
        bool operator()(T const *const *parBlocks, T *sResiduals) const {
            Sophus::SO3Tangent<T> ANG_VEL_CurToRefInCur;
            ns_ctraj::CeresSplineHelper<Order>::template EvaluateLie<T, Sophus::SO3>(
                    parBlocks + SO3_OFFSET, so3IU.second, so3DtInv, nullptr, &ANG_VEL_CurToRefInCur
            );

            Eigen::Map<const Eigen::Vector3<T>> BG(parBlocks[BG_OFFSET]);

            Eigen::Map<Eigen::Vector3<T>> residuals(sResiduals);
            residuals = ANG_VEL_CurToRefInCur + BG - frame->GetGyro().cast<T>();
            residuals = T(weight) * residuals;

            return true;
        }

    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    };
}

#endif //MIMU_IMU_GYRO_FACTOR_HPP
