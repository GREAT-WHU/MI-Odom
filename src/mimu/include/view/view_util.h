#ifndef MIMU_VIEW_UTIL_H
#define MIMU_VIEW_UTIL_H

#include "tiny-viewer/core/viewer.h"
#include "ctraj/core/spline_bundle.h"
#include "config/configor.h"

namespace ns_mimu {
    struct ViewUtil {
    public:
        using SplineBundleType = ns_ctraj::SplineBundle<Configor::Prior::SplineOrder>;

        static std::string DataOutputPath;

    public:
        static void ShowSO3Spline(const SplineBundleType::So3SplineType &spline, double dt, double st, double et);

        static void ShowSO3SplineWithGravity(const SplineBundleType::So3SplineType &spline,
                                             const Eigen::Vector3d &gravity, double dt, double st, double et);
    };
}

#endif //MIMU_VIEW_UTIL_H
