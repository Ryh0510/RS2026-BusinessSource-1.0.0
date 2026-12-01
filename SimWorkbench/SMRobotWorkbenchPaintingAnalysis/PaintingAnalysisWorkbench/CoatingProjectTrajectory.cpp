#include "CoatingProjectTrajectory.h"

#include "RobotQtViewerDocumentController.h"
#include "TrajectoryFrameTransform.h"

#include <SimulationProject/ProjectDocumentService.h>
#include <SprayTrajectoryCore/SprayTrajectory.h>
#include <SprayTrajectoryCore/FanucKinematics/FanucTrajectoryInterpolator.h>
#include <QFileInfo>
#include <QSet>
#include <limits>

namespace robot_qt_viewer {
namespace {
constexpr auto selectionKey = "rws.coating_trajectory";

QJsonObject readExtension(const simulation_project::ProjectDocument& document, const std::string& key)
{
    const auto it = std::find_if(document.extensions.rbegin(), document.extensions.rend(),
        [&](const auto& extension) { return extension.key == key; });
    return it == document.extensions.rend() ? QJsonObject{} :
        QJsonDocument::fromJson(QByteArray::fromStdString(it->serializedPayload)).object();
}

std::optional<Eigen::Vector3d> readPosition(const QJsonArray& values)
{
    if(values.size() != 3) return std::nullopt;
    Eigen::Vector3d result;
    for(int axis = 0; axis < 3; ++axis) {
        result[axis] = values[axis].toDouble(std::numeric_limits<double>::quiet_NaN());
    }
    return result.allFinite() ? std::optional<Eigen::Vector3d>(result) : std::nullopt;
}

double programSpeedMetersPerSecond(const QJsonObject& point)
{
    const auto source = point.value("source").toObject();
    const auto speedUnit = source.value("speed_unit").toString();
    const double speedMmPerSecond = point.value("speed_mm_s").toDouble(source.value("speed_mm_s").toDouble(
        speedUnit == "mm/sec" || speedUnit == "mm/s" ? source.value("speed").toDouble() : 0.0));
    if(speedMmPerSecond > 0.0) return 0.001 * speedMmPerSecond;
    // FANUC joint percentages require a controller model for exact timing.
    return point.value("joint_speed_percent").toDouble() > 0.0 ? 0.05 : 0.0;
}

}

QString enabledCoatingTrajectory(const simulation_project::ProjectDocument& document)
{
    const auto selection = readExtension(document, selectionKey);
    const auto id = selection.value("id").toString();
    if(selection.contains("source")) return id;

    // Older projects only selected the input. Follow its collision results in publication order.
    // Without a stored selection, resolve only a single unambiguous trajectory family.
    QSet<QString> family;
    if(!id.isEmpty()) family.insert(id);
    QString latest = id;
    const QString prefix = QString::fromLatin1(projectTrajectoryPrefix);
    for(const auto& ext : document.extensions) {
        if(ext.key.rfind(projectTrajectoryPrefix, 0) != 0) continue;
        const auto child = QString::fromStdString(ext.key.substr(sizeof(projectTrajectoryPrefix) - 1));
        const auto record = QJsonDocument::fromJson(QByteArray::fromStdString(ext.serializedPayload)).object();
        auto parent = record.value("source_trajectory_id").toString();
        if(parent.startsWith(prefix)) parent.remove(0, prefix.size());
        if(isCollisionResultTrajectory(record) && family.contains(parent)) {
            family.insert(child);
            latest = child;
        } else if(id.isEmpty()) {
            if(!family.isEmpty()) return {};
            family.insert(child);
        }
    }
    return latest;
}

void retainCoatingTrajectorySelection(const simulation_project::ProjectDocument& project,
    simulation_project::ProjectDocument& runtimeSnapshot)
{
    auto& extensions = runtimeSnapshot.extensions;
    extensions.erase(std::remove_if(extensions.begin(), extensions.end(),
        [](const auto& extension) { return extension.key == selectionKey; }), extensions.end());
    const auto id = enabledCoatingTrajectory(project);
    const auto trajectoryKey = projectTrajectoryPrefix + id.toStdString();
    if(id.isEmpty() || std::none_of(extensions.begin(), extensions.end(),
        [&](const auto& extension) { return extension.key == trajectoryKey; })) return;
    const auto selected = std::find_if(project.extensions.begin(), project.extensions.end(),
        [](const auto& extension) { return extension.key == selectionKey; });
    if(selected != project.extensions.end() && readExtension(project, selectionKey).value("id") == id)
        extensions.push_back(*selected);
    else
        extensions.push_back({selectionKey, 1, QJsonDocument(QJsonObject{{"id", id}, {"source", "collision"}})
            .toJson(QJsonDocument::Compact).toStdString()});
}

bool enableCoatingTrajectory(RobotQtViewerDocumentController& controller, const QString& id, QString& error)
{
    const auto source = QString::fromLatin1(coatingTrajectorySelectionSource);
    const auto result = controller.mutateProject(source, ProjectDirtyPolicy::UserEdit,
        [&](simulation_project::ProjectDocumentService& service, bool& changed, std::string& message) {
            auto& document = service.document();
            const auto record = readExtension(document, projectTrajectoryPrefix + id.toStdString());
            spraytrajectory::SprayTrajectory validated;
            QString validationError;
            if(id.isEmpty() || !loadCoatingProjectTrajectory(document, id, record, validated, validationError)) {
                message = (validationError.isEmpty() ? QStringLiteral("请选择项目轨迹。") : validationError).toStdString();
                return false;
            }
            const auto current = readExtension(document, selectionKey);
            if(current.value("id") == id && current.value("source") == QStringLiteral("manual")) return true;
            auto it = std::find_if(document.extensions.begin(), document.extensions.end(),
                [](const auto& extension) { return extension.key == selectionKey; });
            simulation_project::ProjectExtensionDesc reference;
            reference.key = selectionKey;
            reference.version = 1;
            reference.serializedPayload = QJsonDocument(QJsonObject{{"id", id}, {"source", "manual"}})
                .toJson(QJsonDocument::Compact).toStdString();
            if(it == document.extensions.end()) document.extensions.push_back(std::move(reference));
            else *it = std::move(reference);
            changed = true;
            return true;
        });
    if(!result.success) {
        error = result.message;
        return false;
    }
    // Re-enabling the same project trajectory can replace a manually imported file.
    if(!result.changed) controller.publishDocumentChanged(source, false);
    return true;
}

QString projectTrajectoryName(const QJsonObject& record, const QString& id)
{
    auto name = record.value("display_name").toString();
    if(name.isEmpty()) name = record.value("name").toString();
    if(name.isEmpty()) name = record.value("source_filename").toString();
    if(name.isEmpty()) name = QFileInfo(record.value("source_file").toString()).fileName();
    return name.isEmpty() ? id : name;
}

void enableContinuousCoating(spraytrajectory::SprayTrajectory& trajectory)
{
    for(auto& segment : trajectory.segments) {
        segment.sprayEnabled = true;
        // Every interval in this analysis copy uses the workbench's selected coating process.
        segment.processId.clear();
        for(auto& point : segment.points) {
            point.sprayEnabled = true;
            point.processId.clear();
        }
    }
}

spraytrajectory::SprayTrajectory optimizedCoatingNozzleTrajectory(
    const spraytrajectory::SprayTrajectory& trajectory, const Eigen::Vector3d& offset)
{
    auto samples = spraytrajectory::interpolateFanucCntV2(trajectory);
    spraytrajectory::applyNozzleExitOffset(samples, offset);
    spraytrajectory::SprayTrajectory nozzle;
    auto& segment = nozzle.segments.emplace_back();
    segment.points.reserve(samples.size());
    for(const auto& sample : samples) {
        auto& point = segment.points.emplace_back();
        point.time = sample.time;
        point.tcpPose = sample.tcpPose;
        point.velocity = sample.velocity;
        point.pointType = sample.pointType;
        point.sprayEnabled = true;
        point.processId = sample.processId;
    }
    return nozzle;
}

bool loadCoatingProjectTrajectory(const simulation_project::ProjectDocument& document,
    const QString& id, const QJsonObject& record, spraytrajectory::SprayTrajectory& trajectory, QString& error,
    CoatingProjectTrajectoryGeometry* geometry)
{
    const auto points = record.value("points").toArray();
    if(points.isEmpty()) {
        error = QStringLiteral("项目轨迹没有可用于涂层分析的轨迹点。");
        return false;
    }
    Eigen::Isometry3d world;
    if(!trajectoryWorldTransform(document, record, world, error)) return false;

    const bool collisionResult = isCollisionResultTrajectory(record);
    CoatingProjectTrajectoryGeometry loadedGeometry;
    if(collisionResult) {
        loadedGeometry.sprayAxisZSign = record.value("collision_spray_settings").toObject()
            .value("axis_z_sign").toInt();
        if(geometry) loadedGeometry.surfaceTargets.reserve(points.size());
    }
    spraytrajectory::SprayTrajectory loaded;
    loaded.name = projectTrajectoryName(record, id).toStdString();
    for(int index = 0; index < points.size(); ++index) {
        const auto entry = points[index].toObject();
        spraytrajectory::SprayPathPoint point;
        if(!trajectoryPointWorldPose(entry, world, point.tcpPose)) {
            error = QStringLiteral("项目轨迹第 %1 点的位姿无效。").arg(index + 1);
            return false;
        }
        point.velocity = programSpeedMetersPerSecond(entry);
        const bool airMove = entry.value("point_type").toInt() == 2;
        point.pointType = airMove ? spraytrajectory::SprayPathPointType::AirMove :
            spraytrajectory::SprayPathPointType::Regular;
        const auto spray = entry.value("spray").toObject();
        point.sprayEnabled = true;
        point.targetDistance = 0.001 * spray.value("distance_mm").toDouble(
            entry.value("spray_distance_mm").toDouble());
        if(geometry && collisionResult) {
            std::optional<Eigen::Vector3d> targetWorld;
            if(!airMove && spray.value("fixed_target").toBool(true)) {
                auto target = readPosition(spray.value("target_mm").toArray());
                if(!target) target = readPosition(entry.value("surface_target_mm").toArray());
                if(target) {
                    targetWorld = world * (0.001 * *target);
                } else if(std::abs(loadedGeometry.sprayAxisZSign) == 1) {
                    targetWorld = point.tcpPose.translation() + point.targetDistance *
                        loadedGeometry.sprayAxisZSign * point.tcpPose.linear().col(2);
                }
            }
            loadedGeometry.surfaceTargets.push_back(targetWorld);
        }
        if(loaded.segments.empty() || entry.value("starts_new_segment").toBool()) {
            spraytrajectory::SpraySegment segment;
            segment.passIndex = static_cast<int>(loaded.segments.size());
            segment.sprayEnabled = point.sprayEnabled;
            loaded.segments.push_back(std::move(segment));
        }
        loaded.segments.back().points.push_back(std::move(point));
    }
    trajectory = std::move(loaded);
    if(geometry) *geometry = std::move(loadedGeometry);
    return true;
}
}
