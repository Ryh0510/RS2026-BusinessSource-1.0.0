#include "CoatingProjectTrajectory.h"
#include <SimulationProject/ProjectDocument.h>
#include <SprayTrajectoryCore/SprayTrajectory.h>
#include <SprayTrajectoryOptimization/SprayTrajectoryOptimization.h>
#include <QJsonArray>
#include <QJsonDocument>
#include <iostream>

int main()
{
    QJsonArray points;
    for(int role : {2, 1, 0, 1, 2, 2, 1, 0, 1, 2}) {
        points.append(QJsonObject{{"point_type", role}, {"spray_enabled", role != 2}, {"starts_new_segment", points.size() == 5},
            {"position_m", QJsonArray{points.size() * 0.03, 0, 0}},
            {"quaternion_xyzw", QJsonArray{0, 0, 0, 1}}, {"speed_mm_s", 500}});
    }
    QJsonObject record{{"producer", "freeform"}, {"frame", "world"}, {"points", points}};
    simulation_project::ProjectDocument document;
    spraytrajectory::SprayTrajectory trajectory;
    QString error;
    const Eigen::Vector3d offset(0, 0, 0.11);

    for(int scenario : {0, 1, 2}) {
        if(scenario == 1) {
            record["collision_review_passed"] = false;
            record["collision_spray_settings"] = QJsonObject{{"axis_z_sign", -1}};
        }
        if(scenario == 2) record.remove("producer");
        robot_qt_viewer::CoatingProjectTrajectoryGeometry geometry;
        if(!robot_qt_viewer::loadCoatingProjectTrajectory(document, "test", record, trajectory, error, &geometry)) {
            std::cerr << error.toStdString() << '\n';
            return 1;
        }
        const auto waypoints = trajectory.flattenedPoints();
        if(waypoints.size() != static_cast<size_t>(points.size()) || trajectory.segments.size() != 2) return 2;
        const auto nozzle = robot_qt_viewer::optimizedCoatingNozzleTrajectory(trajectory, offset);
        const auto sampled = nozzle.flattenedPoints();
        if(sampled.size() <= waypoints.size() || !sampled.front().tcpPose.translation().isApprox(offset)) return 3;
        const auto verify = [](const auto& path) {
            bool hasTravel = false;
            for(const auto& p : path) {
                const bool travel = p.pointType == spraytrajectory::SprayPathPointType::AirMove;
                hasTravel |= travel;
                if(!p.sprayEnabled) return false;
            }
            return hasTravel;
        };
        if(!verify(waypoints) || !verify(sampled)) {
            std::cerr << "Unexpected gun state on the imported or interpolated path.\n";
            return 4;
        }
        if(scenario == 1 && (geometry.surfaceTargets.size() != waypoints.size() ||
            geometry.surfaceTargets.front().has_value() || !geometry.surfaceTargets[1].has_value())) return 5;
    }
    sprayoptimization::PassSpeedOptimizationTask task;
    task.initialTrajectory = trajectory;
    for(auto& segment : task.initialTrajectory.segments) {
        segment.sprayEnabled = false;
        segment.processId = "imported";
        for(auto& point : segment.points) {
            point.sprayEnabled = false;
            point.processId = "imported";
        }
    }
    auto sharedInput = task.initialTrajectory;
    robot_qt_viewer::enableContinuousCoating(sharedInput);
    for(const auto& point : sharedInput.flattenedPoints()) {
        if(!point.sprayEnabled || !point.processId.empty()) return 11;
    }
    task.options.sprayPointOffsetMeters = 0.11;
    task.options.nominalTrackSpacingMeters = 0.006;
    for(const Eigen::Vector3d& pos : {Eigen::Vector3d(-1,-1,0), Eigen::Vector3d(2,-1,0), Eigen::Vector3d(0,2,0)}) {
        auto& s = task.workpiece.samples.emplace_back();
        s.position = pos;
        s.normal = Eigen::Vector3d::UnitZ();
    }
    task.workpiece.triangleIndices = {0,1,2};
    const auto fit = sprayoptimization::SprayTrajectoryOptimizer::optimizeContinuousPassSpeeds(task);
    if(sprayoptimization::SprayTrajectoryOptimizer::countContinuousSprayPasses(task.initialTrajectory) != 2 ||
        !fit.success || fit.diagnostics.totalMotionSegments != 9 || fit.passes.size() != 2 ||
        std::abs(fit.passes.front().passLengthMeters - 0.15) > 1e-9 ||
        fit.diagnostics.validTargetCount < 175) return 10;
    document.extensions.push_back({"rws.trajectory.input", 1, "{}"});
    record["source_trajectory_id"] = "rws.trajectory.input";
    document.extensions.push_back({"rws.trajectory.result", 1, QJsonDocument(record).toJson().toStdString()});
    if(robot_qt_viewer::enabledCoatingTrajectory(document) != "result") return 6;
    document.extensions.push_back({"rws.coating_trajectory", 1, R"({"id":"input"})"});
    if(robot_qt_viewer::enabledCoatingTrajectory(document) != "result") return 7;
    auto snapshot = document;
    robot_qt_viewer::retainCoatingTrajectorySelection(document, snapshot);
    if(robot_qt_viewer::enabledCoatingTrajectory(snapshot) != "result") return 8;
    document.extensions.back().serializedPayload = R"({"id":"input","source":"manual"})";
    if(robot_qt_viewer::enabledCoatingTrajectory(document) != "input") return 9;
}
