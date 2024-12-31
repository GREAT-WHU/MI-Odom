#include "view/viewer.h"
#include <utility>
#include "ros/ros.h"
#include <vtkPLYReader.h>
#include <vtkSmartPointer.h>
#include <vtkPolyData.h>
#include "util/sampling.hpp"
#include <vtkOBJReader.h>
#include "tiny-viewer/object/imu.h"
#include "tiny-viewer/object/landmark.h"
#include "tiny-viewer/entity/arrow.h"
#include "tiny-viewer/entity/line.h"

namespace ns_mimu {
    std::string Viewer::VR_WIN_NAME = "VR_WIN_NAME";
    std::string Viewer::SPLINE_WIN_NAME = "SPLINE_WIN_NAME";

    Viewer::Viewer(const ns_viewer::MultiViewerConfigor &viewerConfigor, Configor::Ptr configor,
                   StateManager::Ptr stateManager)
            : ns_viewer::MultiViewer(viewerConfigor), configor(std::move(configor)), stateMagr(std::move(stateManager)),
              lastEntities() {
        lastEntities.insert({VR_WIN_NAME, {}});
        lastEntities.insert({SPLINE_WIN_NAME, {}});

        // if load ply file fails, then create virtual markers on a ball
        // if (!InitSceneFromObj(this->configor->preference.ObjFileForDisplay, 800)) {
        //     InitVirtualMarkers(500, 10.0);
        // }
    }

    Viewer::Ptr Viewer::Create(const Configor::Ptr &configor, const StateManager::Ptr &stateManager) {
        ns_viewer::MultiViewerConfigor viewerConfigor({VR_WIN_NAME, SPLINE_WIN_NAME}, "MIMU");
        // config the output path
        viewerConfigor.output.dataOutputPath = configor->dataStream.OutputPath;
        viewerConfigor.camera.at(VR_WIN_NAME).fx = 300;
        viewerConfigor.camera.at(VR_WIN_NAME).fy = 300;
        viewerConfigor.camera.at(SPLINE_WIN_NAME).fx = 300;
        viewerConfigor.camera.at(SPLINE_WIN_NAME).fy = 300;
        return std::make_shared<Viewer>(viewerConfigor, configor, stateManager);
    }

    void Viewer::RunViewer() {
        this->RunInMultiThread();
        // waiting for the viewer active
        // if (!this->WaitForActive(5000)) {
        //     spdlog::warn("the viewer is still inactive after waiting for 5000 (ms), try to quit 'mimu'...");
        //     LOCK_MIMU_STATUS
        //     MIMUStatus::StateManager::CurStatus |= MIMUStatus::StateManager::Status::ShouldQuit;
        // }
        while (!this->IsActive()) {
            spdlog::warn("waiting multi-thread tiny-viewer active...");
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        spdlog::info("'Viewer::RunViewer' has been booted, thread id: {}.", MIMU_TO_STR(std::this_thread::get_id()));

        ros::Rate rate(configor->preference.IncrementalOptRate);
        bool hasNotInit = true;

        while (ros::ok() && this->IsActive()) {
            auto status = MIMUStatus::GetStatusPackSafely();
            if (!MIMUStatus::IsWith(MIMUStatus::StateManager::Status::NewStateNeedToDraw, status.StateMagr)) {
                continue;
            }
            if (hasNotInit) {
                InitializeViewer(status);
                hasNotInit = false;
            }

            // update the right window
            UpdateSplineWindow(status);

            {
                LOCK_MIMU_STATUS
                MIMUStatus::StateManager::CurStatus ^= MIMUStatus::StateManager::Status::NewStateNeedToDraw;
            }
            // sleep and spin once
            rate.sleep();
            ros::spinOnce();
        }

        spdlog::warn("'Viewer::RunViewer' quits normally.");

        LOCK_MIMU_STATUS
        MIMUStatus::StateManager::CurStatus |= MIMUStatus::StateManager::Status::ShouldQuit;
    }

    void Viewer::InitializeViewer(const MIMUStatus::StatusPack &status) {
        // initialize the camera view for spline window
        const auto &c = _configor.camera.at(SPLINE_WIN_NAME);
        auto renderState = pangolin::OpenGlRenderState(
                pangolin::ProjectionMatrix(c.width, c.height, c.fx, c.fy, c.cx, c.cy, c.near, c.far),
                pangolin::ModelViewLookAt(2.0f, 2.0f, 2.0f, ExpandStdVec3(c.initViewPoint), pangolin::AxisZ));
        this->SetCamView(renderState, SPLINE_WIN_NAME);

        // draw the gravity
        auto gravity = stateMagr->GetStatePackSafely(
                status.ValidStateEndTime - Configor::Preference::StatePublishDelay
        )->gravity;
        auto gravityEntity = ns_viewer::Arrow::Create(
                gravity.normalized().cast<float>(), {0.0, 0.0, 0.0}, ns_viewer::Colour::Blue(), 4.0f
        );
        this->AddEntity(gravityEntity, VR_WIN_NAME);
        this->AddEntity(gravityEntity, SPLINE_WIN_NAME);

        // draw markers
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr points(new pcl::PointCloud<pcl::PointXYZRGB>());
        points->resize(virMarkers.size());
        for (int i = 0; i < static_cast<int>(virMarkers.size()); ++i) {
            const auto &m = virMarkers.at(i);

            points->at(i).x = static_cast<float>(m.first(0));
            points->at(i).y = static_cast<float>(m.first(1));
            points->at(i).z = static_cast<float>(m.first(2));
            points->at(i).r = static_cast<std::uint32_t>(m.second.r * 255.0f);
            points->at(i).g = static_cast<std::uint32_t>(m.second.g * 255.0f);
            points->at(i).b = static_cast<std::uint32_t>(m.second.b * 255.0f);
        }
        this->AddEntity(ns_viewer::Cloud<pcl::PointXYZRGB>::Create(points, 15.0f), VR_WIN_NAME);

    }

    void Viewer::UpdateSplineWindow(const MIMUStatus::StatusPack &status) {
        // remove old entities in the spline window
        this->RemoveEntity(lastEntities.at(SPLINE_WIN_NAME), SPLINE_WIN_NAME);

        // visualization for two seconds
        const double eTime = status.ValidStateEndTime - Configor::Preference::StatePublishDelay, sTime = eTime - 2.0;

        std::vector<ns_viewer::Entity::Ptr> curEntities;

        // -----------
        // coordinates
        // -----------
        const double dt = 0.01;
        std::vector<double> times;
        times.reserve(static_cast<std::size_t>((eTime - sTime) / dt + 1));
        for (double t = sTime; t < eTime;) {
            times.push_back(t);
            t += dt;
        }
        // for each obtained states
        auto statePacks = stateMagr->GetStatePackSafely(times);
        for (const auto &pack: statePacks) {
            if (pack == std::nullopt) { continue; }
            ns_viewer::Posef pose;
            if (configor->preference.VisualizeVelocityInBody) {
                // visualization in-body linear velocity rather than world-frame ones
                pose = ns_viewer::Posed(pack->SO3_CurToRef.matrix(), Eigen::Vector3d::Zero()).cast<float>();
            } else {
                pose = ns_viewer::Posed(pack->SO3_CurToRef.matrix(), Eigen::Vector3d::Zero()).cast<float>();
            }
            // time span from sTime to eTime, size from 0.01f to 0.15f
            double s = 0.01 + 0.14 * (pack->timestamp - sTime) / (eTime - sTime);
            curEntities.push_back(ns_viewer::Coordinate::Create(pose, static_cast<float>(s)));
        }

        // record the indexes for entities-removing in the next time
        auto &curEntityIds = lastEntities.at(SPLINE_WIN_NAME);
        curEntityIds.clear();
        curEntityIds.resize(curEntities.size());
        for (int i = 0; i < static_cast<int>(curEntities.size()); ++i) {
            curEntityIds.at(i) = curEntities.at(i)->GetId();
        }

        this->AddEntity(curEntities, SPLINE_WIN_NAME);
    }

    void Viewer::InitVirtualMarkers(int n, double r) {
        const double phi = (std::sqrt(5.0) - 1.0) * 0.5;
        virMarkers = std::vector<std::pair<Eigen::Vector3d, ns_viewer::Colour>>(n);
        for (int i = 1; i < n + 1; ++i) {
            auto z = (2.0 * i - 1.0) / n - 1;
            auto x = std::sqrt(1.0 - z * z) * std::cos(2.0 * M_PI * i * phi);
            auto y = std::sqrt(1.0 - z * z) * std::sin(2.0 * M_PI * i * phi);
            Eigen::Vector3d(x * r, y * r, z * r);
            virMarkers.at(i - 1) = {Eigen::Vector3d(x * r, y * r, z * r), ns_viewer::Entity::GetUniqueColour()};
        }
    }

    bool Viewer::InitSceneFromObj(const std::string &plyFilename, int n) {
        if (!std::filesystem::exists(plyFilename)) {
            return false;
        }

        std::default_random_engine engine(std::chrono::steady_clock::now().time_since_epoch().count());
        std::uniform_real_distribution<float> grayUniformDist(0.0f, 1.0f);

        // Create a PLY reader
        vtkSmartPointer<vtkOBJReader> reader = vtkSmartPointer<vtkOBJReader>::New();
        reader->SetFileName(plyFilename.c_str());
        reader->Update();

        // Get the output polydata
        vtkSmartPointer<vtkPolyData> polydata = vtkSmartPointer<vtkPolyData>::New();
        polydata->ShallowCopy(reader->GetOutput());

        // add point cloud
        pcl::PointCloud<pcl::PointXYZ>::Ptr pointCloud(new pcl::PointCloud<pcl::PointXYZ>);
        pointCloud->resize(polydata->GetNumberOfPoints());

        vtkSmartPointer<vtkPoints> points = polydata->GetPoints();
        auto virMarkersTemp = std::vector<std::pair<Eigen::Vector3d, ns_viewer::Colour>>(polydata->GetNumberOfPoints());
        for (vtkIdType i = 0; i < points->GetNumberOfPoints(); i++) {
            double point[3];
            points->GetPoint(i, point);
            pointCloud->at(i).x = static_cast<float>(point[0]);
            pointCloud->at(i).y = static_cast<float>(point[1]);
            pointCloud->at(i).z = static_cast<float>(point[2]);

            virMarkersTemp.at(i).first = Eigen::Vector3d(ExpandAryVec3(point));
            float gray = grayUniformDist(engine);
            virMarkersTemp.at(i).second = ns_viewer::Colour(gray, gray, gray, 0.8f);
        }
        this->RemoveEntity(VR_WIN_NAME);
        this->AddEntity(ns_viewer::Coordinate::Create(ns_viewer::Posef()), VR_WIN_NAME);
        this->AddEntity(
                ns_viewer::Cloud<pcl::PointXYZ>::Create(pointCloud, 10.0f, ns_viewer::Colour::White()), VR_WIN_NAME
        );

        // create virtual markers
        virMarkers = SamplingWoutReplace2(
                engine, virMarkersTemp, std::min(n, static_cast<int>(pointCloud->size()))
        );

        // add polygons
        // vtkSmartPointer<vtkCellArray> polygons = polydata->GetPolys();
        // vtkIdType ptNum, *ptIdAry;
        // for (polygons->InitTraversal(); polygons->GetNextCell(ptNum, ptIdAry);) {
        //     std::vector<Eigen::Vector3f> verts(ptNum);
        //     for (vtkIdType i = 0; i < ptNum; i++) {
        //         double point[3];
        //         points->GetPoint(ptIdAry[i], point);
        //         verts.at(i) = Eigen::Vector3d(ExpandAryVec3(point)).cast<float>();
        //     }
        //     float gray = grayUniformDist(engine);
        //     this->AddEntity(
        //             ns_viewer::Polygon::Create(verts, true, ns_viewer::Colour(gray, gray, gray, 0.8f)), VR_WIN_NAME
        //     );
        // }

        // add obj data
        this->AddObjEntity(plyFilename, VR_WIN_NAME);
        return true;
    }
}