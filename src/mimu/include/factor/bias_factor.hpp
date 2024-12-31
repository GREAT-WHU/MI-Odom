#ifndef MIMU_BIAS_FACTOR_HPP
#define MIMU_BIAS_FACTOR_HPP

namespace ns_mimu {

    struct BiasFactor {
    private:
        Eigen::Vector3d biasPriori;
        Eigen::Matrix3d weight;

    public:
        BiasFactor(Eigen::Vector3d biasPriori, const Eigen::Matrix3d &var) : biasPriori(std::move(biasPriori)) {
            weight = Eigen::LLT<Eigen::Matrix3d>(var.inverse()).matrixL().transpose();
        }

        static auto Create(const Eigen::Vector3d &biasPriori, const Eigen::Matrix3d &var) {
            return new ceres::DynamicAutoDiffCostFunction<BiasFactor>(new BiasFactor(biasPriori, var));
        }

        static std::size_t TypeHashCode() {
            return typeid(BiasFactor).hash_code();
        }

    public:
        /**
         * param blocks:
         * [ bias ]
         */
        template<class T>
        bool operator()(T const *const *parBlocks, T *sResiduals) const {
            Eigen::Map<const Eigen::Vector3<T>> bias(parBlocks[0]);

            Eigen::Map<Eigen::Vector3<T>> residuals(sResiduals);
            residuals = bias - biasPriori;
            residuals = weight * residuals;

            return true;
        }
    };
}

#endif //MIMU_BIAS_FACTOR_HPP
