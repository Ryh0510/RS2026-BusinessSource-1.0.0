#include "FreeformWorkpiecePlacement.h"
#include "PlanningDataSource.h"
#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerDocumentController.h"
#include "RobotQtViewerViewportPorts.h"
#include "UserCoordinateFrame.h"
#include <SimulationProject/ProjectDocumentService.h>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <algorithm>
#include <cmath>

namespace robot_qt_viewer {
namespace {
QJsonObject extensionObject(const simulation_project::ProjectDocument& document, const std::string& key) {
    for(const auto& extension : document.extensions) if(extension.key == key)
        return QJsonDocument::fromJson(QByteArray::fromStdString(extension.serializedPayload)).object();
    return {};
}
void setExtension(simulation_project::ProjectDocument& document, const std::string& key, const QJsonObject& value) {
    simulation_project::ProjectExtensionDesc extension;
    extension.key = key; extension.version = 1;
    extension.serializedPayload = QJsonDocument(value).toJson(QJsonDocument::Compact).toStdString();
    auto found = std::find_if(document.extensions.begin(), document.extensions.end(),
        [&](const auto& item) { return item.key == key; });
    if(found == document.extensions.end()) document.extensions.push_back(std::move(extension));
    else *found = std::move(extension);
}
QJsonObject transformJson(const simulation_project::TransformDesc& pose) {
    return {{"x", pose.x}, {"y", pose.y}, {"z", pose.z},
        {"roll", pose.roll}, {"pitch", pose.pitch}, {"yaw", pose.yaw}};
}
simulation_project::TransformDesc readTransform(const QJsonObject& value) {
    return {value.value("x").toDouble(), value.value("y").toDouble(), value.value("z").toDouble(),
        value.value("roll").toDouble(), value.value("pitch").toDouble(), value.value("yaw").toDouble()};
}
bool retainTrajectory(simulation_project::ProjectDocument& document, const PlanningDataSnapshot& snapshot,
    const QJsonObject& savedPlacements, FreeformTrajectoryHandoff handoff, QString& error) {
    if(!snapshot.hasTrajectory()) return true;
    const auto object = std::find_if(document.objects.begin(), document.objects.end(),
        [&](const auto& item) { return item.id == snapshot.modelObjectId.toStdString(); });
    if(object == document.objects.end()) { error = "Trajectory workpiece no longer exists"; return false; }
    const auto localFromWorld = coordinateTransform(object->transform).inverse();
    const auto userFromWorkpiece = coordinateTransform(readTransform(savedPlacements.value(snapshot.modelObjectId).toObject()));
    QJsonArray points;
    struct PreviewPoint {
        const spraytrajectory::SprayPathPoint* point;
        const spraytrajectory::SpraySegment* segment;
    };
    std::vector<PreviewPoint> previewPoints;
    for(const auto& segment : snapshot.trajectory.segments) {
        for(const auto& point : segment.points) previewPoints.push_back({&point, &segment});
    }
    // Preserve the existing flattened playback order and effective spray state.
    std::stable_sort(previewPoints.begin(), previewPoints.end(), [](const auto& a, const auto& b) {
        return a.point->time < b.point->time;
    });
    const spraytrajectory::SpraySegment* previousSegment = nullptr;
    for(const auto& preview : previewPoints) {
        const auto& point = *preview.point;
        const Eigen::Isometry3d localPose = snapshot.worldCoordinates ? localFromWorld * point.tcpPose : point.tcpPose;
        const Eigen::Isometry3d pose = userFromWorkpiece * localPose;
        if(!pose.matrix().allFinite()) { error = "Invalid freeform trajectory pose"; return false; }
        const Eigen::Quaterniond rotation(pose.linear());
        const bool sprayEnabled = point.sprayEnabled && preview.segment->sprayEnabled;
        const bool airMove = point.pointType == spraytrajectory::SprayPathPointType::AirMove;
        QJsonObject entry{{"position_m", QJsonArray{pose.translation().x(), pose.translation().y(), pose.translation().z()}},
            {"quaternion_xyzw", QJsonArray{rotation.x(), rotation.y(), rotation.z(), rotation.w()}},
            {"time_s", point.time}, {"spray_enabled", sprayEnabled},
            {"point_type", airMove ? 2 : 0},
            {"spray_axis", snapshot.sprayAxis},
            {"source", QJsonObject{{"motion", "L"}, {"speed_unit", "mm/sec"},
                {"speed", point.velocity > 0 ? point.velocity * 1000.0 : 50.0}, {"termination", "FINE"}}}};
        // The planner's signed standoff is measured along its configured tool axis.
        // Store the marker in the same workpiece frame as the TCP pose.
        if(std::isfinite(point.targetDistance)) entry["spray_distance_mm"] = 1000.0 * point.targetDistance;
        if(sprayEnabled && !airMove &&
            snapshot.sprayAxis >= 0 && snapshot.sprayAxis < 6 && std::isfinite(point.targetDistance)) {
            const double sign = snapshot.sprayAxis % 2 ? -1.0 : 1.0;
            const Eigen::Vector3d target = pose.translation() +
                (sign * point.targetDistance) * pose.linear().col(snapshot.sprayAxis / 2);
            if(target.allFinite()) entry["preview_surface_target_m"] = QJsonArray{target.x(), target.y(), target.z()};
        }
        if(previousSegment && previousSegment != preview.segment && !snapshot.previewSegmentsConnected)
            entry["starts_new_segment"] = true;
        previousSegment = preview.segment;
        points.append(entry);
    }
    const QString id = QStringLiteral("freeform-") + snapshot.modelObjectId;
    const QJsonObject record{{"library_id", id}, {"display_name", snapshot.modelName + QStringLiteral(" / Freeform")},
        {"frame", "user"}, {"workpiece_id", snapshot.modelObjectId}, {"producer", "freeform"},
        {"spray_axis", snapshot.sprayAxis}, {"feed_axis", snapshot.feedAxis}, {"points", points}};
    setExtension(document, "rws.trajectory." + id.toStdString(), record);
    if(handoff == FreeformTrajectoryHandoff::RobotRun)
        setExtension(document, "rws.active_trajectory", QJsonObject{{"id", id}});
    if(handoff == FreeformTrajectoryHandoff::CoatingAnalysis)
        setExtension(document, "rws.coating_trajectory", QJsonObject{{"id", id}, {"source", "freeform"}});
    return true;
}

bool hideActiveFreeformPreview(simulation_project::ProjectDocument& document)
{
    auto active = extensionObject(document, "rws.active_trajectory");
    const auto id = active.value("id").toString();
    if(id.isEmpty() || active.value("hidden").toBool()) return false;
    const auto record = extensionObject(document, "rws.trajectory." + id.toStdString());
    if(record.value("producer") != "freeform") return false;
    active["hidden"] = true;
    setExtension(document, "rws.active_trajectory", active);
    return true;
}
}

bool placeFreeformWorkpieces(RobotQtViewerDocumentContext& context, bool planning, QString& error,
    const PlanningDataSnapshot* trajectory, FreeformTrajectoryHandoff handoff) {
    const auto previous = context.document();
    auto candidate = previous;
    synchronizeUserCoordinateFrame(candidate,context.motionPlanningViewport());
    constexpr const char* key = "rws.freeform_workpiece_placement";
    auto record = extensionObject(candidate, key);
    QJsonArray ids = record.value("object_ids").toArray();
    QJsonObject placements = record.value("object_placement_in_user").toObject();
    const bool wasPlanning = record.value("placement") == QStringLiteral("planning");
    bool hasObjects = false;
    const auto user = userCoordinateFrame(candidate);
    // Convert world snapshots while the source workpiece still has its original pose.
    const bool retainsTrajectory = trajectory && trajectory->hasTrajectory();
    if(planning) handoff = FreeformTrajectoryHandoff::Retain;
    const bool selectsRobotTrajectory = retainsTrajectory && handoff == FreeformTrajectoryHandoff::RobotRun;
    if(retainsTrajectory && !retainTrajectory(candidate, *trajectory, placements, handoff, error)) return false;
    for(auto& object : candidate.objects) {
        if(!belongsToUserFrame(candidate, object)) continue;
        const auto id = QString::fromStdString(object.id);
        if(planning && (!wasPlanning || !ids.contains(id))) {
            const auto saved = placements.value(id);
            const auto expected = sceneObjectWorldTransform(candidate, object, readTransform(saved.toObject()));
            const bool unchangedPlacement = saved.isObject() &&
                (coordinateTransform(object.transform).matrix() - coordinateTransform(expected).matrix()).cwiseAbs().maxCoeff() <= 1e-12;
            // Reuse the stored relative pose on a mode roundtrip. Recomputing
            // inverse(USER) * WORLD on each entry accumulates floating error.
            // An actual workpiece edit still replaces the saved local pose.
            if(!unchangedPlacement)
                placements[id] = transformJson(sceneObjectEditTransform(candidate, object));
        }
        if(planning && !ids.contains(id)) ids.append(id);
        if(!ids.contains(id)) continue;
        hasObjects = true;
        object.transform = planning ? simulation_project::TransformDesc{}
            : sceneObjectWorldTransform(candidate, object, readTransform(placements.value(id).toObject()));
    }
    const bool hidPreview = (planning || (retainsTrajectory && !selectsRobotTrajectory)) && hideActiveFreeformPreview(candidate);
    if(!hasObjects && !retainsTrajectory && !hidPreview) return true;
    if(hasObjects) {
        record["object_ids"] = ids;
        record["object_placement_in_user"] = placements;
        record["placement"] = planning ? "planning" : "user";
        if(!record.contains("saved_user_frame")) record["saved_user_frame"] = QJsonObject{
            {"x", user.x}, {"y", user.y}, {"z", user.z}, {"roll", user.roll}, {"pitch", user.pitch}, {"yaw", user.yaw}};
        setExtension(candidate, key, record);
    }
    auto* viewport = context.assemblyViewport();
    if(!viewport) { error = "Workpiece placement viewport unavailable"; return false; }
    // Publish the document first: downstream modules may clear stale previews.
    // Then update object geometry and the retained primary path together.
    const auto source = retainsTrajectory && handoff == FreeformTrajectoryHandoff::CoatingAnalysis
        ? freeformCoatingHandoffSource : "freeform.workpiecePlacement";
    const auto result = context.documentController().mutateProject(QString::fromLatin1(source), ProjectDirtyPolicy::UserEdit,
        [&](simulation_project::ProjectDocumentService& service, bool& changed, std::string&) {
            changed = true;
            service.document() = candidate;
            return true;
        });
    if(!result.success) { error = result.message; return false; }
    if(!viewport->applyWorkpiecePlacementDocument(candidate)) {
        context.documentController().mutateProject("freeform.workpiecePlacementRollback", ProjectDirtyPolicy::UserEdit,
            [&](simulation_project::ProjectDocumentService& service, bool& changed, std::string&) {
                service.document() = previous; changed = true; return true;
            });
        viewport->applyWorkpiecePlacementDocument(previous);
        error = "Cannot synchronize workpiece and trajectory placement";
        return false;
    }
    return true;
}
}
