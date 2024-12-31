#include "view/view_util.h"
#include "tiny-viewer/entity/arrow.h"
#include "tiny-viewer/object/landmark.h"
#include "tiny-viewer/entity/line.h"
#include "tiny-viewer/entity/coordinate.h"

namespace ns_mimu {
    std::string ViewUtil::DataOutputPath = {};

    void ViewUtil::ShowSO3Spline(const ViewUtil::SplineBundleType::So3SplineType &spline,
                                 double dt, double st, double et) {
        auto config = ns_viewer::ViewerConfigor().WithWinName("SO3 Spline");
        config.output.dataOutputPath = DataOutputPath;
        ns_viewer::Viewer viewer(config);
        for (double t = st; t < et;) {
            auto pose = ns_viewer::Posed(spline.Evaluate(t).matrix(), {(t - spline.MinTime()) * 5.0, 0.0, 0.0}, t);
            viewer.AddEntity(ns_viewer::Coordinate::Create(pose.cast<float>()));
            t += dt;
        }
        viewer.RunInSingleThread();
    }

    void ViewUtil::ShowSO3SplineWithGravity(const ViewUtil::SplineBundleType::So3SplineType &spline,
                                            const Eigen::Vector3d &gravity, double dt, double st, double et) {
        auto config = ns_viewer::ViewerConfigor().WithWinName("SO3 Spline With Gravity");
        config.output.dataOutputPath = DataOutputPath;
        ns_viewer::Viewer viewer(config);
        for (double t = st; t < et;) {
            auto pose = ns_viewer::Posed(spline.Evaluate(t).matrix(), {(t - spline.MinTime()) * 5.0, 0.0, 0.0}, t);
            viewer.AddEntity(ns_viewer::Coordinate::Create(pose.cast<float>()));
            t += dt;
        }
        viewer.AddEntity(ns_viewer::Arrow::Create(
                gravity.cast<float>().normalized(), {0.0, 0.0, 0.0}, ns_viewer::Colour::Blue(), 4.0f
        ));
        viewer.RunInSingleThread();
    }
}