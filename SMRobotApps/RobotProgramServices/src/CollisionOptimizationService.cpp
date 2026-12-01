#include <NativePlanning/ProjectMotionPlanning/CollisionOptimizationService.h>
#include "CollisionSprayGeometry.h"
#include "IntervalSearchPolicy.h"
#include <NativePlanning/ProjectMotionPlanning/CollisionTrajectoryIo.h>
#include <NativePlanning/ProjectMotionPlanning/ExternalPlanningJson.h>
#include <NativePlanning/ProjectMotionPlanning/FanucConfiguration.h>
#include <NativePlanning/ProjectMotionPlanning/ProjectMotionPlanning.h>
#include <NativePlanning/ProjectMotionPlanning/ProjectTrajectoryRecord.h>
#include <NativePlanning/ProjectMotionPlanning/VirtualBaffleEnvironment.h>
#include <SimulationProject/ProjectIo.h>
#include <SimulationRuntime/ProjectSimulationRuntime.h>
#include <QCryptographicHash>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QHash>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonParseError>
#include <QSaveFile>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QUuid>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rws_native_planning {
namespace {
using EndpointKind = CollisionEndpointItem::Kind;

QString utf8(const std::string& value)
{
    return QString::fromStdString(value);
}

std::filesystem::path toFsPath(const QString& value)
{
    return std::filesystem::u8path(value.toUtf8().constData());
}

QJsonObject endpointJson(const CollisionEndpointItem& endpoint, const QString& robot)
{
    switch(endpoint.kind) {
    case EndpointKind::Link: return {{"robot_id", robot}, {"link_name", endpoint.id}};
    case EndpointKind::Attachment: return {{"attachment_id", endpoint.id}};
    case EndpointKind::Workpiece: return {{"object_id", endpoint.id}};
    }
    throw std::runtime_error("Unsupported collision endpoint.");
}

void ensureDefaultVirtualBaffleExtension(simulation_project::ProjectDocument& scene)
{
    const std::string baffleKey = VirtualBaffleEnvironment::extensionKey;
    const auto found = std::find_if(scene.extensions.begin(), scene.extensions.end(),
        [&](const auto& ext) { return ext.key == baffleKey; });
    if(found == scene.extensions.end()) {
        simulation_project::ProjectExtensionDesc ext;
        ext.key = baffleKey;
        ext.version = 1;
        ext.serializedPayload = "{\"enabled\":true,\"visible\":true,\"thickness_mm\":1,\"fit_tolerance_mm\":100}";
        scene.extensions.push_back(std::move(ext));
    }
}

template<typename Container, typename Item>
void upsertById(Container& records, const Item& record)
{
    const auto found = std::find_if(records.begin(), records.end(),
        [&](const auto& item) { return item.id == record.id; });
    if(found == records.end()) records.push_back(record);
    else *found = record;
}

QJsonObject readJsonFileIfValid(const std::filesystem::path& filePath)
{
    QFile file(QString::fromStdString(filePath.u8string()));
    if(!file.open(QIODevice::ReadOnly)) return {};
    QJsonParseError err;
    const auto doc = QJsonDocument::fromJson(file.readAll(), &err);
    return err.error == QJsonParseError::NoError && doc.isObject() ? doc.object() : QJsonObject{};
}

QByteArray readRawFileIfPresent(const std::filesystem::path& filePath)
{
    QFile file(QString::fromStdString(filePath.u8string()));
    return file.open(QIODevice::ReadOnly) ? file.readAll() : QByteArray{};
}

void writeBytesAtomically(const std::filesystem::path& filePath, const QByteArray& bytes)
{
    QSaveFile out(QString::fromStdString(filePath.u8string()));
    if(!out.open(QIODevice::WriteOnly) || out.write(bytes) != bytes.size() || !out.commit()) {
        throw std::runtime_error("Cannot write collision optimization file: " + filePath.filename().u8string());
    }
}

void writeJsonAtomically(const std::filesystem::path& filePath, const QJsonObject& object)
{
    writeBytesAtomically(filePath, QJsonDocument(object).toJson(QJsonDocument::Compact));
}

bool sameOptimizationPhysics(const QJsonObject& a, const QJsonObject& b)
{
    static const char* kKeys[] = {
        "robot_id", "joint_names", "frame", "workpiece_id", "tool_attachment_id", "tcp_link", "link_from_tcp",
        "collision_endpoints", "minimum_clearance_enabled", "minimum_clearance_m", "pose_scoring",
        "collision_spray_settings", "spray_distance_adjustment_range_mm",
        "point_search_step_angle_deg", "point_search_step_distance_mm", "point_search_roll_step_deg"
    };
    for(const char* key : kKeys) {
        if(a.value(QLatin1String(key)) != b.value(QLatin1String(key))) return false;
    }
    return true;
}

int computeWorkflowPercent(const QJsonObject& event)
{
    if(event.value("type").toString() != QStringLiteral("collision_workflow_progress")) return 0;
    const auto fraction = [&](const char* name) { return std::clamp(event.value(name).toDouble(), 0., 1.); };
    const double total = std::max(1., event.value("total_controls").toDouble());
    const double ik = std::clamp(event.value("ik_done").toDouble() / total, 0., 1.);
    const double controls = std::clamp(event.value("controls_done").toDouble() / total, 0., 1.);
    const auto controlRounds = std::max(1, event.value("control_round_budget").toInt() +
        event.value("precision_control_round_budget").toInt());
    const double controlRoundsCompleted = event.value("control_rounds_completed").toDouble() +
        event.value("precision_control_rounds_completed").toDouble();
    const double controlIteration = std::clamp(controlRoundsCompleted / controlRounds, 0., 1.);
    const double controlProgress = std::max(controls, controlIteration);
    return std::min(98, int(14. * ik + 24. * controlProgress + 12. * fraction("scan_fraction") +
        42. * fraction("repair_fraction") + 7. * fraction("final_fraction")));
}

QString stageDisplayName(const QString& stage, bool precision)
{
    if(stage == QStringLiteral("ik")) return QStringLiteral("CUDA 初始逆解筛查");
    if(stage == QStringLiteral("collision")) return precision ?
        QStringLiteral("单点精密二次搜索") : QStringLiteral("单点球面无碰撞搜索");
    if(stage == QStringLiteral("interval_scan")) return QStringLiteral("1 mm 稠密区间碰撞扫描");
    if(stage == QStringLiteral("interval_repair")) return precision ?
        QStringLiteral("区间精密二次搜索") : QStringLiteral("碰撞区间锚点修复");
    if(stage == QStringLiteral("final_review")) return QStringLiteral("CNTv2 整轨独立复核");
    if(stage == QStringLiteral("cnt_candidate_repair")) return QStringLiteral("CNTv2 候选修复");
    if(stage == QStringLiteral("complete")) return QStringLiteral("全部复核通过");
    if(stage == QStringLiteral("best_available")) return QStringLiteral("复核完成，保留本次最优轨迹");
    return stage.isEmpty() ? QStringLiteral("原生 GPU + OpenMP 规划中") : stage;
}

QString formatExecutionMetrics(std::size_t gpuCalls, std::size_t gpuSeeds, int openmpWorkers)
{
    QStringList parts;
    parts << QStringLiteral("GPU IK %1 批 / %2 种子").arg(gpuCalls).arg(gpuSeeds);
    if(openmpWorkers > 0) parts << QStringLiteral("OpenMP %1 线程").arg(openmpWorkers);
    return parts.join(QStringLiteral(" · "));
}

QString extractFailureSummary(const QJsonObject& report)
{
    if(report.contains("error") && !report.value("error").toString().isEmpty()) {
        return report.value("error").toString();
    }
    QStringList diagMessages;
    for(const auto& item : report.value("diagnostics").toArray()) {
        const auto d = item.toObject();
        const QString code = d.value("code").toString();
        if(code == QStringLiteral("collision_main_configuration_v1") ||
            code == QStringLiteral("joint_limits_ignored_collision_screening_v1")) {
            continue;
        }
        const QString msg = d.value("message").toString();
        if(!msg.isEmpty()) diagMessages << msg;
    }
    if(!diagMessages.isEmpty()) return diagMessages.join(QStringLiteral("；"));
    return report.value("failure_reason").toString();
}

bool parseFiniteSixJoints(const QJsonArray& arr, std::vector<double>& out)
{
    if(arr.size() != 6) return false;
    std::vector<double> vals;
    vals.reserve(6);
    for(const auto& item : arr) {
        if(!item.isDouble() || !std::isfinite(item.toDouble())) return false;
        vals.push_back(item.toDouble());
    }
    out = std::move(vals);
    return true;
}

} // namespace

QVector<CollisionTrajectoryChoiceItem> CollisionOptimizationService::listTrajectories(
    const simulation_project::ProjectDocument& document)
{
    QVector<CollisionTrajectoryChoiceItem> choices;
    for(const auto& [id, record] : rws_native_program::listRunTrajectoryRecords(document)) {
        if(record.value("preview_only").toBool() || record.value("points").toArray().isEmpty()) continue;
        choices.append({id, record.value("display_name").toString(record.value("name").toString(id))});
    }
    for(const auto& plan : MotionPlanningProjectStore::plans(document)) {
        if(!plan.cartesianControlPoints.points.empty()) {
            choices.append({utf8(plan.id), utf8(plan.name.empty() ? plan.id : plan.name)});
        }
    }
    return choices;
}

QString CollisionOptimizationService::activeTrajectoryId(
    const simulation_project::ProjectDocument& document)
{
    const auto active = rws_native_program::readRunTrajectoryRecord(document, "rws.active_trajectory")
        .value("id").toString();
    if(active.isEmpty() || active.startsWith(QStringLiteral("rws.trajectory."))) return active;
    return QStringLiteral("rws.trajectory.") + active;
}

QJsonObject CollisionOptimizationService::readTrajectory(
    const simulation_project::ProjectDocument& document,
    const QString& id)
{
    if(id.isEmpty()) return {};
    const auto record = rws_native_program::readRunTrajectoryRecord(document, id.toStdString());
    if(!record.isEmpty()) return record;
    for(const auto& plan : MotionPlanningProjectStore::plans(document)) {
        if(utf8(plan.id) != id) continue;
        QJsonArray points;
        for(const auto& point : plan.cartesianControlPoints.points) {
            const Eigen::Quaterniond rotation(point.tcpPose.linear());
            const auto position = point.tcpPose.translation();
            points.append(QJsonObject{
                {"position_m", QJsonArray{position.x(), position.y(), position.z()}},
                {"quaternion_xyzw", QJsonArray{rotation.x(), rotation.y(), rotation.z(), rotation.w()}},
                {"time_s", point.time}
            });
        }
        QJsonArray joints;
        for(const auto& joint : plan.jointNames) joints.append(utf8(joint));
        return {{"robot_id", utf8(plan.robotId)}, {"joint_names", joints}, {"frame", "world"},
            {"name", utf8(plan.name)}, {"points", points}};
    }
    return {};
}

QString CollisionOptimizationService::resolveRobotForRecord(
    const simulation_project::ProjectDocument& document,
    const QJsonObject& record,
    const QString& selectedRobotFallback)
{
    const auto robot = record.value("robot_id").toString();
    if(!robot.isEmpty()) return robot;
    if(!selectedRobotFallback.isEmpty()) return selectedRobotFallback;
    if(!document.view.selectedRobot.empty()) return utf8(document.view.selectedRobot);
    if(!document.robots.empty()) return utf8(document.robots.front().id);
    return {};
}

QString CollisionOptimizationService::resolveRobotForTrajectory(
    const simulation_project::ProjectDocument& document,
    const QString& trajectoryId,
    const QString& selectedRobotFallback)
{
    return resolveRobotForRecord(document, readTrajectory(document, trajectoryId), selectedRobotFallback);
}

QVector<CollisionEndpointItem> CollisionOptimizationService::buildEndpoints(
    const simulation_project::ProjectDocument& document,
    const std::filesystem::path& basePath,
    const QString& trajectoryId,
    const QString& selectedRobotFallback,
    const QStringList& knownLinkNames)
{
    const auto record = readTrajectory(document, trajectoryId);
    const auto robot = resolveRobotForRecord(document, record, selectedRobotFallback);
    if(robot.isEmpty()) return {};

    QVector<CollisionEndpointItem> endpoints;
    for(const QString& linkName : knownLinkNames) {
        endpoints.push_back({EndpointKind::Link, linkName, linkName, false});
    }
    if(endpoints.isEmpty()) {
        simulation_runtime::ProjectSimulationRuntime runtime;
        const auto loaded = runtime.loadProject(document, basePath);
        if(!loaded.success) throw std::runtime_error(loaded.message);
        if(const auto* actual = runtime.robot(robot.toStdString())) {
            for(const auto& name : actual->model.linkNames) {
                endpoints.push_back({EndpointKind::Link, utf8(name), utf8(name), false});
            }
        }
    }
    for(const auto& attachment : document.mountedAttachments) {
        if(!attachment.enabled) continue;
        const auto mount = std::find_if(document.robotMounts.begin(), document.robotMounts.end(),
            [&](const auto& item) {
                return item.id == attachment.mountFrameId && item.robotId == robot.toStdString();
            });
        if(mount == document.robotMounts.end()) continue;
        const auto asset = std::find_if(document.attachmentAssets.begin(), document.attachmentAssets.end(),
            [&](const auto& item) { return item.id == attachment.assetId; });
        const bool isTool = asset != document.attachmentAssets.end() &&
            (asset->assetKind.empty() ? asset->assetType : asset->assetKind) == "tool";
        const auto label = isTool ? QStringLiteral("工具 · %1") : QStringLiteral("附件 · %1");
        endpoints.push_back({EndpointKind::Attachment, utf8(attachment.id),
            label.arg(utf8(attachment.name.empty() ? attachment.id : attachment.name)), isTool});
    }
    for(const auto& object : document.objects) {
        if(object.objectType == "workpiece") {
            endpoints.push_back({EndpointKind::Workpiece, utf8(object.id),
                utf8(object.name.empty() ? object.id : object.name), true});
        }
    }
    const auto saved = record.value("collision_endpoints").toObject();
    if(!saved.isEmpty()) {
        for(auto& endpoint : endpoints) {
            const auto side = endpoint.kind == EndpointKind::Workpiece ? "b" : "a";
            endpoint.selected = saved.value(side).toArray().contains(endpointJson(endpoint, robot));
        }
    }
    return endpoints;
}

namespace {
QJsonObject collisionSpraySettings(const CollisionOptimizationParams& params)
{
    QJsonObject spray{{"axis_z_sign", params.sprayAxisSign}, {"input_kind", params.sprayInputKind}};
    if(params.uniformSpray) spray["distance_mm"] = params.sprayMm;
    if(!params.lowerFollowsGlobal) spray["lower_boundary_distance_mm"] = params.lowerSprayMm;
    if(!params.upperFollowsGlobal) spray["upper_boundary_distance_mm"] = params.upperSprayMm;
    return spray;
}
}

QJsonObject CollisionOptimizationService::buildSprayPreview(
    QJsonObject record, const CollisionOptimizationParams& params)
{
    const auto points = record.value("points").toArray();
    if(points.isEmpty()) return {};
    auto resolved = nlohmann::json::parse(QJsonDocument(points).toJson(QJsonDocument::Compact).toStdString());
    const auto settings = nlohmann::json::parse(QJsonDocument(collisionSpraySettings(params)).toJson(QJsonDocument::Compact).toStdString());
    detail::resolveCollisionSprayGeometry(resolved, settings);
    using Json = nlohmann::json;
    Json previewPoints = Json::array();
    for(const auto& point : resolved) {
        auto preview = Json{{"position_m", point.at("position_m")}, {"quaternion_xyzw", point.at("quaternion_xyzw")}};
        if(point.contains("surface_target_mm")) preview["surface_target_mm"] = point.at("surface_target_mm");
        if(point.value("starts_new_segment", false)) preview["starts_new_segment"] = true;
        previewPoints.push_back(std::move(preview));
    }
    return {{"frame", record.value("frame")}, {"workpiece_id", record.value("workpiece_id")},
        {"points", QJsonDocument::fromJson(QByteArray::fromStdString(previewPoints.dump())).array()},
        {"collision_spray_preview", true}};
}

CollisionOptimizationParams CollisionOptimizationService::inferDefaults(
    const simulation_project::ProjectDocument& document,
    const QString& trajectoryId,
    bool virtualBafflesVisible)
{
    const auto record = readTrajectory(document, trajectoryId);
    CollisionOptimizationParams params;
    params.trajectory = trajectoryId;
    params.virtualBafflesVisible = virtualBafflesVisible;
    const auto clearance = record.value("collision_clearance_policy").toObject();
    params.clearanceEnabled = clearance.value("enabled").toBool(
        record.value("minimum_clearance_enabled").toBool(params.clearanceEnabled));
    params.clearanceMm = 1000. * clearance.value("minimum_m").toDouble(
        record.value("minimum_clearance_m").toDouble(params.clearanceMm / 1000.));
    params.scoring = record.value("pose_scoring").toString(QStringLiteral("production"));
    params.adjustmentMm = record.value("spray_distance_adjustment_range_mm").toDouble(params.adjustmentMm);
    params.forwardAxis = record.value("transition_forward_axis").toString(QStringLiteral("+X"));
    params.pointSearchRounds = std::clamp(record.value("point_search_rounds").toInt(16), 1, 1000);
    params.stepAngleDeg = std::clamp(record.value("point_search_step_angle_deg").toDouble(3.0), 0.1, 30.0);
    params.stepDistanceMm = std::clamp(record.value("point_search_step_distance_mm").toDouble(3.0), 0.1, 1000.0);
    params.rollStepDeg = std::clamp(record.value("point_search_roll_step_deg").toDouble(3.0), 0.0, 180.0);

    const auto spraySettings = record.value("collision_spray_settings").toObject();
    const auto topSpray = record.value("spray").toObject();
    const auto points = record.value("points").toArray();
    const auto first = points.isEmpty() ? QJsonObject{} : points.first().toObject();
    const auto pointSpray = first.value("spray").toObject();
    const auto axis = pointSpray.value("axis_tool").toArray();
    const QString topAxis = topSpray.value("axis").toString();
    int inferredSign = params.sprayAxisSign;
    if(axis.size() == 3) {
        inferredSign = axis[2].toDouble() < 0 ? -1 : 1;
    } else if(topAxis.compare(QStringLiteral("+z"), Qt::CaseInsensitive) == 0) {
        inferredSign = 1;
    } else if(topAxis.compare(QStringLiteral("-z"), Qt::CaseInsensitive) == 0) {
        inferredSign = -1;
    }
    params.sprayAxisSign = spraySettings.value("axis_z_sign").toInt(inferredSign);
    params.uniformSpray = spraySettings.contains("distance_mm") ||
        (!record.isEmpty() && (record.value("format") == "ls" || record.value("format") == "mod"));
    params.sprayInputKind = QStringLiteral("preserve");
    params.lowerFollowsGlobal = !spraySettings.contains("lower_boundary_distance_mm");
    params.upperFollowsGlobal = !spraySettings.contains("upper_boundary_distance_mm");
    params.lowerSprayMm = spraySettings.value("lower_boundary_distance_mm").toDouble(50.);
    params.upperSprayMm = spraySettings.value("upper_boundary_distance_mm").toDouble(50.);
    const auto cnt = record.value("ls_export_cnt").toObject();
    params.middleCnt = cnt.value("middle").toInt(100);
    params.transitionCnt = cnt.value("transition").toInt(100);
    params.sprayMm = spraySettings.value("distance_mm").toDouble(
        pointSpray.value("distance_mm").toDouble(first.value("spray_distance_mm").toDouble(0.)));
    return params;
}

simulation_project::ProjectDocument CollisionOptimizationService::buildCollisionEnvironmentScene(
    simulation_project::ProjectDocument scene,
    const CollisionOptimizationParams& params,
    const QString& selectedRobotFallback,
    bool* hasValidPairSet)
{
    const QString robotId = resolveRobotForTrajectory(scene, params.trajectory, selectedRobotFallback);
    const std::string robot = robotId.toStdString();
    scene.collision.query.enabled = true;
    ensureDefaultVirtualBaffleExtension(scene);

    for(auto& desc : scene.robots) {
        if(robot.empty() || desc.id == robot) desc.collisionEnabled = true;
    }

    simulation_project::CollisionSelectionSetDesc a, b;
    a.id = a.name = std::string(detectorId()) + "_A";
    b.id = b.name = std::string(detectorId()) + "_B";
    for(const auto& endpoint : params.endpoints) {
        if(!endpoint.selected) continue;
        simulation_project::CollisionSelectionSetMemberDesc member;
        switch(endpoint.kind) {
        case EndpointKind::Link:
            if(robot.empty()) continue;
            member.robotId = robot;
            member.linkName = endpoint.id.toStdString();
            a.members.push_back(member);
            break;
        case EndpointKind::Attachment:
            member.attachmentId = endpoint.id.toStdString();
            a.members.push_back(member);
            break;
        case EndpointKind::Workpiece:
            member.objectId = endpoint.id.toStdString();
            b.members.push_back(member);
            break;
        }
    }
    for(auto& object : scene.objects) {
        if(object.objectType != "workpiece") continue;
        if(b.members.empty() || std::any_of(b.members.begin(), b.members.end(),
            [&](const auto& m) { return m.objectId == object.id; })) {
            object.collisionEnabled = true;
        }
    }

    const bool pairValid = !a.members.empty() && !b.members.empty();
    if(hasValidPairSet) *hasValidPairSet = pairValid;
    if(pairValid) {
        simulation_project::CollisionDetectorDesc detector;
        detector.id = detector.name = detectorId();
        detector.type = "SelectedObjects";
        detector.queryPolicy = "BetweenSets";
        detector.selectionSetAId = a.id;
        detector.selectionSetBId = b.id;
        detector.enabled = true;
        detector.distance = params.clearanceEnabled;
        detector.nearestPoints = params.clearanceEnabled;
        detector.visualization.visible = true;
        detector.visualization.showNearestPoints = params.clearanceEnabled;
        upsertById(scene.collision.selectionSets, a);
        upsertById(scene.collision.selectionSets, b);
        upsertById(scene.collision.detectors, detector);
    }
    return scene;
}

CollisionOptimizationImportResult CollisionOptimizationService::prepareTrajectoryImport(
    const QString& filename,
    const QString& preferredRobot)
{
    auto record = loadCollisionTrajectoryFile(filename, QStringLiteral("user"));
    return prepareTrajectoryRecordImport(std::move(record), filename, preferredRobot);
}

CollisionOptimizationImportResult CollisionOptimizationService::prepareTrajectoryRecordImport(
    QJsonObject record,
    const QString& filename,
    const QString& preferredRobot)
{
    const int count = record.value("points").toArray().size();
    if(count <= 0) throw std::runtime_error("轨迹没有可用的笛卡尔点。");
    const bool spline = record.value("contains_ls_spline").toBool();
    if(record.value("robot_id").toString().isEmpty() && !preferredRobot.isEmpty()) {
        record["robot_id"] = preferredRobot;
    }
    const auto token = QUuid::createUuid().toString(QUuid::WithoutBraces);
    const auto id = QStringLiteral("rws.trajectory.") + token;
    record["library_id"] = token;
    record["display_name"] = QFileInfo(filename).fileName();
    record.remove("preview_only");
    simulation_project::ProjectDocument fragment;
    rws_native_program::appendRunTrajectoryRecord(fragment, id.toStdString(), record);
    return {id, count, spline, fragment.extensions.front()};
}

QByteArray CollisionOptimizationService::computeSceneGeometryIdentity(
    simulation_project::ProjectDocument scene,
    const std::filesystem::path& projectFilePath)
{
    scene.view = {};
    scene.collision.query.enabled = true;
    scene.collision.visualization = {};
    scene.collision.selectionSets.erase(std::remove_if(scene.collision.selectionSets.begin(),
        scene.collision.selectionSets.end(), [&](const auto& item) {
            return item.id == std::string(detectorId()) + "_A" || item.id == std::string(detectorId()) + "_B";
        }), scene.collision.selectionSets.end());
    scene.collision.detectors.erase(std::remove_if(scene.collision.detectors.begin(),
        scene.collision.detectors.end(), [&](const auto& item) {
            return item.id == detectorId();
        }), scene.collision.detectors.end());
    for(auto& detector : scene.collision.detectors) detector.visualization = {};
    for(auto& robot : scene.robots) robot.initialJoints.clear();
    scene.extensions.erase(std::remove_if(scene.extensions.begin(), scene.extensions.end(),
        [&](const auto& item) {
            return item.key.rfind("rws.frame.", 0) == 0 ||
                item.key == "rws.active_trajectory" ||
                item.key == VirtualBaffleEnvironment::extensionKey ||
                item.key.rfind("rws.trajectory.", 0) == 0;
        }), scene.extensions.end());

    QTemporaryDir temporary;
    const QString filename = temporary.filePath(QStringLiteral("input.sys.json"));
    std::string error;
    if(!temporary.isValid() || !simulation_project::saveProjectDocument(toFsPath(filename), scene, &error)) {
        throw std::runtime_error("Cannot fingerprint project: " + error);
    }
    QFile file(filename);
    if(!file.open(QIODevice::ReadOnly)) throw std::runtime_error("Cannot read project fingerprint.");
    QCryptographicHash hash(QCryptographicHash::Sha256);
    if(!hash.addData(&file)) throw std::runtime_error("Cannot hash project snapshot.");
    hash.addData(QByteArray::fromStdString(projectFilePath.generic_u8string()));
    return hash.result();
}

QByteArray CollisionOptimizationService::computeJobIdentity(
    const simulation_project::ProjectDocument& scene,
    const std::filesystem::path& projectFilePath,
    const QString& trajectoryId)
{
    QCryptographicHash hash(QCryptographicHash::Sha256);
    hash.addData(computeSceneGeometryIdentity(scene, projectFilePath));
    hash.addData(QJsonDocument(readTrajectory(scene, trajectoryId)).toJson(QJsonDocument::Compact));
    return hash.result();
}

CollisionOptimizationPreparedJob CollisionOptimizationService::prepareJob(
    simulation_project::ProjectDocument scene,
    const std::filesystem::path& basePath,
    const std::filesystem::path& projectFilePath,
    const CollisionOptimizationParams& params,
    const QString& selectedRobotFallback,
    const std::vector<double>& liveJointValues)
{
    CollisionOptimizationPreparedJob job;
    job.scene = std::move(scene);
    job.base = basePath;
    job.trajectory = params.trajectory;
    job.source = readTrajectory(job.scene, params.trajectory);
    auto points = job.source.value("points").toArray();
    if(points.isEmpty()) throw std::runtime_error("请先选择或加载包含笛卡尔点的轨迹。");
    job.sceneIdentity = computeSceneGeometryIdentity(job.scene, projectFilePath);
    job.identity = computeJobIdentity(job.scene, projectFilePath, params.trajectory);

    const auto folder = QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation) +
        QStringLiteral("/collision-optimization/") + QUuid::createUuid().toString(QUuid::WithoutBraces);
    if(!QDir().mkpath(folder)) throw std::runtime_error("无法创建碰撞优化任务目录。");
    job.directory = toFsPath(folder);

    const QString robotQStr = resolveRobotForRecord(job.scene, job.source, selectedRobotFallback);
    const auto robot = robotQStr.toStdString();
    if(robot.empty()) throw std::runtime_error("请先在场景中加载并选择关联的机器人。");
    job.robotId = robotQStr;

    auto joints = job.source.value("joint_names").toArray();
    if(joints.isEmpty()) {
        simulation_runtime::ProjectSimulationRuntime runtime;
        const auto loaded = runtime.loadProject(job.scene, job.base);
        if(!loaded.success) throw std::runtime_error(loaded.message);
        const auto* actual = runtime.robot(robot);
        if(!actual) throw std::runtime_error("场景中找不到该轨迹关联的机器人模型。");
        std::vector<QString> names(actual->model.dof());
        for(const auto& joint : actual->model.joints) {
            if(joint.dofIndex >= 0 && static_cast<std::size_t>(joint.dofIndex) < names.size()) {
                names[joint.dofIndex] = utf8(joint.name);
            }
        }
        for(const auto& name : names) joints.append(name);
    }
    if(joints.size() != 6) throw std::runtime_error("碰撞优化需要六轴机器人轨迹。");
    for(const auto& j : joints) job.jointNames.push_back(j.toString().toStdString());

    if(liveJointValues.size() == job.jointNames.size() &&
        std::all_of(liveJointValues.begin(), liveJointValues.end(), [](double v) { return std::isfinite(v); })) {
        job.initialJointValues = liveJointValues;
        for(auto& desc : job.scene.robots) {
            if(desc.id != robot) continue;
            desc.initialJoints.clear();
            for(std::size_t idx = 0; idx < job.jointNames.size(); ++idx) {
                desc.initialJoints.push_back({job.jointNames[idx], liveJointValues[idx]});
            }
        }
    }

    double time = 0;
    for(int i = 0; i < points.size(); ++i) {
        auto point = points[i].toObject();
        if(point.contains("time_s")) time = point.value("time_s").toDouble();
        else {
            const auto source = point.value("source").toObject();
            const auto position = point.value("position_m").toArray();
            if(i) {
                const auto previous = points[i - 1].toObject().value("position_m").toArray();
                if(position.size() != 3 || previous.size() != 3) throw std::runtime_error("轨迹点缺少坐标。");
                const Eigen::Vector3d delta(position[0].toDouble() - previous[0].toDouble(),
                    position[1].toDouble() - previous[1].toDouble(), position[2].toDouble() - previous[2].toDouble());
                const double speed = source.value("speed_mm_s").toDouble(source.value("speed").toDouble(500.));
                time += std::max(.035, delta.norm() * 1000. / std::max(1., speed));
            }
            point["time_s"] = time;
        }
        point["motion"] = QStringLiteral("L");
        point["effective_motion"] = QStringLiteral("L");
        point["motion_policy_version"] = QStringLiteral("destination-motion-v1");
        point.remove("joint_speed_percent");
        for(const auto* key : {"original_pose", "collision_forward_direction", "collision_control_id",
            "collision_parent_edge", "collision_search_clearance_ceiling_m", "collision_search_clearance_m",
            "robot_solution"}) {
            point.remove(key);
        }
        points[i] = point;
    }

    QJsonArray endpointsA, endpointsB;
    QStringList selectedAttachmentIds;
    for(const auto& endpoint : params.endpoints) {
        if(!endpoint.selected) continue;
        const auto value = endpointJson(endpoint, robotQStr);
        if(endpoint.kind == EndpointKind::Attachment) selectedAttachmentIds.append(endpoint.id);
        if(endpoint.kind == EndpointKind::Workpiece) endpointsB.append(value);
        else endpointsA.append(value);
    }
    if(endpointsA.isEmpty() || endpointsB.isEmpty()) {
        throw std::runtime_error("碰撞对两侧都至少需要选择一个构件。");
    }

    bool pairValid = false;
    job.scene = buildCollisionEnvironmentScene(std::move(job.scene), params, selectedRobotFallback, &pairValid);
    if(!pairValid) throw std::runtime_error("碰撞对两侧都至少需要选择一个构件。");

    const auto spray = collisionSpraySettings(params);

    job.request = {
        {"version", 1},
        {"collision_workflow", true},
        {"ignore_joint_limits", true},
        {"robot_id", robotQStr},
        {"joint_names", joints},
        {"use_snapshot_seed", true},
        {"detector_ids", QJsonArray{QString::fromLatin1(detectorId())}},
        {"minimum_clearance_enabled", params.clearanceEnabled},
        {"minimum_clearance_m", params.clearanceEnabled ? params.clearanceMm / 1000. : 0.},
        {"collision_endpoints", QJsonObject{{"a", endpointsA}, {"b", endpointsB}}},
        {"ls_export_cnt", QJsonObject{{"middle", params.middleCnt}, {"transition", params.transitionCnt}}},
        {"pose_scoring", params.scoring},
        {"collision_spray_settings", spray},
        {"spray_distance_adjustment_range_mm", params.adjustmentMm},
        {"transition_forward_axis", params.forwardAxis},
        {"point_search_rounds", std::clamp(params.pointSearchRounds, 1, 1000)},
        {"precision_search_enabled", params.precisionSearchEnabled},
        {"interval_repair_rounds", 9},
        {"point_search_step_angle_deg", std::clamp(params.stepAngleDeg, 0.1, 30.0)},
        {"point_search_step_distance_mm", std::clamp(params.stepDistanceMm, 0.1, 1000.0)},
        {"point_search_roll_step_deg", std::clamp(params.rollStepDeg, 0.0, 180.0)},
        {"rws_motion_mode", QStringLiteral("linear_only")},
        {"motion_policy_version", QStringLiteral("destination-motion-v1")},
        {"frame", job.source.value("frame").toString(QStringLiteral("user"))},
        {"points", points}
    };
    for(const auto* key : {"workpiece_id", "tool_attachment_id", "tcp_link", "link_from_tcp"}) {
        if(job.source.contains(key)) job.request[key] = job.source[key];
    }
    if(!job.request.contains("tool_attachment_id") && !job.request.contains("tcp_link") &&
        selectedAttachmentIds.size() == 1) {
        const std::string candidateToolId = selectedAttachmentIds.front().toStdString();
        const auto mounted = std::find_if(job.scene.mountedAttachments.begin(), job.scene.mountedAttachments.end(),
            [&](const auto& item) { return item.enabled && item.id == candidateToolId; });
        if(mounted != job.scene.mountedAttachments.end()) {
            const auto asset = std::find_if(job.scene.attachmentAssets.begin(), job.scene.attachmentAssets.end(),
                [&](const auto& item) { return item.id == mounted->assetId; });
            if(asset != job.scene.attachmentAssets.end() &&
                std::any_of(asset->functionalFrames.begin(), asset->functionalFrames.end(),
                    [](const auto& f) { return f.frameType == "tcp"; })) {
                job.request["tool_attachment_id"] = selectedAttachmentIds.front();
            }
        }
    }

    writeJsonAtomically(job.directory / "source_trajectory.json", job.source);
    return job;
}

CollisionOptimizationPreparedJob CollisionOptimizationService::prepareContinuationJob(
    simulation_project::ProjectDocument scene,
    const std::filesystem::path& basePath,
    const std::filesystem::path& projectFilePath,
    const CollisionOptimizationParams& params,
    const QString& selectedRobotFallback,
    const std::vector<double>& liveJointValues,
    const CollisionOptimizationPreparedJob* previousJob,
    const QJsonObject& lastReport)
{
    if(!previousJob || previousJob->directory.empty()) {
        return prepareJob(std::move(scene), basePath, projectFilePath, params, selectedRobotFallback, liveJointValues);
    }
    if(!matchesSceneGeometryOnly(scene, projectFilePath, *previousJob)) {
        throw std::runtime_error("场景几何或坐标系已变更，无法在旧结果基础上继续优化；请点击“开始优化”重新计算。");
    }

    auto next = prepareJob(std::move(scene), basePath, projectFilePath, params, selectedRobotFallback, liveJointValues);
    next.trajectory = previousJob->trajectory;
    next.source = previousJob->source;
    writeJsonAtomically(next.directory / "source_trajectory.json", next.source);
    for(const char* carriedFile : {
        "collision-workflow-latest-trajectory.json",
        "collision-workflow-native-checkpoint.json",
        "free.oringe.txt"
    }) {
        const auto srcPath = previousJob->directory / carriedFile;
        if(std::filesystem::exists(srcPath)) {
            std::error_code ec;
            std::filesystem::copy_file(srcPath, next.directory / carriedFile,
                std::filesystem::copy_options::overwrite_existing, ec);
        }
    }

    const QJsonObject checkpoint = readJsonFileIfValid(previousJob->directory / "collision-workflow-native-checkpoint.json");
    const QJsonObject latestSnapshot = readJsonFileIfValid(previousJob->directory / "collision-workflow-latest-trajectory.json");
    const QJsonObject repairedFromReport = lastReport.value("repaired_request").toObject();

    const bool physicsUnchanged = sameOptimizationPhysics(previousJob->request, next.request);
    if(!checkpoint.isEmpty() && physicsUnchanged) {
        QJsonObject resumed = checkpoint;
        resumed["collision_workflow"] = true;
        resumed["ls_export_cnt"] = next.request.value("ls_export_cnt");
        resumed["pose_scoring"] = next.request.value("pose_scoring");
        resumed["point_search_rounds"] = next.request.value("point_search_rounds");
        resumed["interval_repair_rounds"] = next.request.value("interval_repair_rounds");
        resumed["precision_search_enabled"] = next.request.value("precision_search_enabled");

        auto state = resumed.value("collision_workflow_state").toObject();
        const int intervalRound = state.value("interval_round").toInt(1);
        const int controlRound = state.value("control_round").toInt(1);
        const int maxControlRounds = next.request.value("point_search_rounds").toInt(16);
        const int intervalBudget = next.request.value("interval_repair_rounds").toInt();
        const bool precisionPending = params.precisionSearchEnabled &&
            state.value("precision_interval_round").toInt(1) <= detail::maximumIntervalRepairRounds;
        const bool controlExhausted = state.value("phase").toString() == QStringLiteral("controls") &&
            controlRound > maxControlRounds && !precisionPending;
        if((intervalRound > intervalBudget && !precisionPending) || controlExhausted) {
            state["phase"] = QStringLiteral("controls");
            state["control_round"] = 1;
            state["control_rounds_completed"] = 0;
            state["standard_controls_finished"] = false;
            state["precision_controls_finished"] = false;
            state["precision_control_round"] = 1;
            state["precision_interval_round"] = 1;
            state["interval_round"] = 1;
            state["interval_rounds_completed"] = 0;
            state["round"] = 1;
            state["search_cache"] = QJsonObject{};
            resumed["collision_workflow_state"] = state;
        }
        next.request = resumed;
        next.resumedFromCheckpoint = true;
        return next;
    }

    QJsonArray basePoints = repairedFromReport.value("points").toArray();
    if(basePoints.isEmpty()) basePoints = latestSnapshot.value("points").toArray();
    if(basePoints.isEmpty()) basePoints = checkpoint.value("points").toArray();
    if(!basePoints.isEmpty()) {
        for(int i = 0; i < basePoints.size(); ++i) {
            auto p = basePoints[i].toObject();
            p["motion"] = QStringLiteral("L");
            p["effective_motion"] = QStringLiteral("L");
            p["motion_policy_version"] = QStringLiteral("destination-motion-v1");
            p.remove("joint_speed_percent");
            p.remove("robot_solution");
            p.remove("collision_search_clearance_ceiling_m");
            p.remove("collision_search_clearance_m");
            p.remove("collision_clearance_qualified");
            p.remove("collision_clearance_status");
            if(p.contains("spray")) {
                p["spray_distance_mm"] = p.value("spray").toObject().value("distance_mm");
            }
            basePoints[i] = p;
        }
        next.request["points"] = basePoints;
        const bool sprayDefinitionChanged =
            previousJob->request.value("collision_spray_settings") != next.request.value("collision_spray_settings");
        if(!sprayDefinitionChanged) {
            auto preservedSpray = next.request.value("collision_spray_settings").toObject();
            preservedSpray["input_kind"] = QStringLiteral("preserve");
            preservedSpray.remove("distance_mm");
            next.request["collision_spray_settings"] = preservedSpray;
        }
        next.resumedFromCheckpoint = true;
    }
    return next;
}

bool CollisionOptimizationService::matchesJobInputs(
    const simulation_project::ProjectDocument& currentScene,
    const std::filesystem::path& projectFilePath,
    const CollisionOptimizationPreparedJob& job)
{
    return !readTrajectory(currentScene, job.trajectory).isEmpty() &&
        computeJobIdentity(currentScene, projectFilePath, job.trajectory) == job.identity;
}

bool CollisionOptimizationService::matchesSceneGeometryOnly(
    const simulation_project::ProjectDocument& currentScene,
    const std::filesystem::path& projectFilePath,
    const CollisionOptimizationPreparedJob& job)
{
    return computeSceneGeometryIdentity(currentScene, projectFilePath) == job.sceneIdentity;
}

QJsonObject CollisionOptimizationService::executeJob(
    const CollisionOptimizationPreparedJob& job,
    const std::function<bool()>& cancelled,
    const std::function<void(const CollisionOptimizationProgressEvent&)>& onProgress)
{
    QJsonObject result;
    try {
        const auto requestBytes = QJsonDocument(job.request).toJson(QJsonDocument::Compact);
        writeBytesAtomically(job.directory / "request.json", requestBytes);
        int previousRoundCount = 0;
        int currentPercent = 0;
        std::size_t gpuCalls = 0;
        std::size_t gpuSeeds = 0;
        int openmpWorkers = 0;

        const auto report = runExternalPlanningJson(job.scene, job.base,
            requestBytes.toStdString(), job.directory, cancelled,
            [&](const std::string& payload) {
                if(!onProgress) return;
                const auto event = QJsonDocument::fromJson(QByteArray::fromStdString(payload)).object();
                const QString type = event.value("type").toString();
                if(type == QStringLiteral("acceleration_profile")) {
                    gpuCalls += std::size_t(std::max(0, event.value("gpu_calls").toInt()));
                    gpuSeeds += std::size_t(std::max(0.0, event.value("gpu_seeds").toDouble()));
                    CollisionOptimizationProgressEvent snap;
                    snap.gpuCalls = gpuCalls;
                    snap.gpuSeeds = gpuSeeds;
                    snap.openmpWorkers = openmpWorkers;
                    onProgress(snap);
                    return;
                }
                if(type == QStringLiteral("collision_engine_ready") ||
                    type == QStringLiteral("collision_batch_execution")) {
                    openmpWorkers = std::max(openmpWorkers, event.value("workers").toInt());
                    CollisionOptimizationProgressEvent snap;
                    snap.gpuCalls = gpuCalls;
                    snap.gpuSeeds = gpuSeeds;
                    snap.openmpWorkers = openmpWorkers;
                    onProgress(snap);
                    return;
                }
                if(type == QStringLiteral("coverage_batch_execution")) {
                    openmpWorkers = std::max(openmpWorkers, event.value("openmp_workers").toInt());
                    CollisionOptimizationProgressEvent snap;
                    snap.gpuCalls = gpuCalls;
                    snap.gpuSeeds = gpuSeeds;
                    snap.openmpWorkers = openmpWorkers;
                    onProgress(snap);
                    return;
                }
                if(type == QStringLiteral("spray_search_center")) {
                    CollisionOptimizationProgressEvent snap;
                    snap.hasSprayCenterUpdate = true;
                    const auto coordinates = event.value("world_m").toArray();
                    if(coordinates.size() == 3 && std::all_of(coordinates.begin(), coordinates.end(),
                        [](const auto& value) { return value.isDouble() && std::isfinite(value.toDouble()); })) {
                        snap.sprayCenterWorld = std::array<double, 3>{coordinates[0].toDouble(), coordinates[1].toDouble(), coordinates[2].toDouble()};
                    }
                    snap.gpuCalls = gpuCalls;
                    snap.gpuSeeds = gpuSeeds;
                    snap.openmpWorkers = openmpWorkers;
                    onProgress(snap);
                    return;
                }
                if(type == QStringLiteral("preview_state")) {
                    std::vector<double> q;
                    if(parseFiniteSixJoints(event.value("q_rad").toArray(), q)) {
                        CollisionOptimizationProgressEvent snap;
                        snap.previewJoints = std::move(q);
                        snap.hasPreviewJoints = true;
                        snap.gpuCalls = gpuCalls;
                        snap.gpuSeeds = gpuSeeds;
                        snap.openmpWorkers = openmpWorkers;
                        onProgress(snap);
                    }
                    return;
                }
                if(type == QStringLiteral("online_candidate_layer")) {
                    for(const auto& candVal : event.value("candidates").toArray()) {
                        const auto cand = candVal.toObject();
                        if(!cand.value("valid").toBool() || !cand.value("rejection").toString().isEmpty()) continue;
                        std::vector<double> q;
                        if(parseFiniteSixJoints(cand.value("q_rad").toArray(), q)) {
                            CollisionOptimizationProgressEvent snap;
                            snap.previewJoints = std::move(q);
                            snap.hasPreviewJoints = true;
                            snap.gpuCalls = gpuCalls;
                            snap.gpuSeeds = gpuSeeds;
                            snap.openmpWorkers = openmpWorkers;
                            onProgress(snap);
                            break;
                        }
                    }
                    return;
                }
                if(type != QStringLiteral("collision_workflow_progress")) return;
                const int completed = event.value("control_rounds_completed").toInt() +
                    event.value("interval_rounds_completed").toInt() +
                    event.value("precision_control_rounds_completed").toInt() +
                    event.value("precision_interval_rounds_completed").toInt();
                currentPercent = std::max(computeWorkflowPercent(event),
                    std::min(98, currentPercent + std::max(0, completed - previousRoundCount)));
                previousRoundCount = completed;

                const QString stageId = event.value("stage").toString();
                const QString stage = stageDisplayName(stageId,
                    event.value("search_pass").toString() == QStringLiteral("precision"));
                const int round = event.value("round").toInt();
                const int roundBudget = event.value("round_budget").toInt();
                const int totalControls = event.value("total_controls").toInt();
                const int controlsDone = event.value("controls_done").toInt();
                const int collisionIntervals = event.value("collision_intervals").toInt(-1);

                QStringList lines;
                QString header = stage;
                if((stageId == QStringLiteral("collision") || stageId == QStringLiteral("interval_repair")) && round > 0 && roundBudget > 0) {
                    header += QStringLiteral("（第 %1/%2 轮）").arg(round).arg(roundBudget);
                }
                lines << header;
                QStringList details;
                const auto trial = event.value("final_candidate_retry").toObject();
                if(stageId == QStringLiteral("cnt_candidate_repair") && !trial.isEmpty()) {
                    const int edge = trial.value("edge_index").toInt();
                    const int count = trial.value("combinations").toInt();
                    details << QStringLiteral("轨迹点 %1–%2").arg(edge + 1).arg(edge + 2);
                    if(trial.value("phase").toString() == QStringLiteral("full_path"))
                        details << QStringLiteral("整轨验证候选组合 #%1（共 %2 组）").arg(trial.value("pair_index").toInt() + 1).arg(count);
                    else
                        details << QStringLiteral("局部筛选 %1 组候选").arg(count);
                }
                if(totalControls > 0) {
                    details << QStringLiteral("控制点 %1/%2 安全").arg(controlsDone).arg(totalControls);
                }
                if(collisionIntervals >= 0) {
                    details << QStringLiteral("待修复区间 %1").arg(collisionIntervals);
                }
                details << formatExecutionMetrics(gpuCalls, gpuSeeds, openmpWorkers);
                lines << details.join(QStringLiteral(" · "));

                CollisionOptimizationProgressEvent snap;
                snap.percent = currentPercent;
                snap.liveSummary = lines.join(QStringLiteral("\n"));
                snap.gpuCalls = gpuCalls;
                snap.gpuSeeds = gpuSeeds;
                snap.openmpWorkers = openmpWorkers;
                onProgress(snap);
            });
        result = QJsonDocument::fromJson(QByteArray::fromStdString(report)).object();
        if(result.isEmpty()) throw std::runtime_error("Invalid native collision workflow report.");
        writeBytesAtomically(job.directory / "report.json", QByteArray::fromStdString(report));
    } catch(const std::exception& error) {
        result = {{"error", QString::fromUtf8(error.what())}};
        try { writeJsonAtomically(job.directory / "report.json", result); }
        catch(const std::exception&) {}
    }
    return result;
}

bool CollisionOptimizationService::isQualifiedReport(const QJsonObject& report)
{
    if(!report.value("success").toBool() || !report.value("final_review_passed").toBool() ||
        report.value("cancelled").toBool() || report.value("validation_pending").toBool() || report.contains("error")) {
        return false;
    }
    for(const char* key : {"collision_intervals", "collision_samples", "unknown_samples", "ik_failed_samples"}) {
        const auto v = report.value(QLatin1String(key));
        if(!v.isDouble() || v.toInt(-1) != 0) return false;
    }
    return true;
}

CollisionOptimizationOutcomeSummary CollisionOptimizationService::summarizeOutcome(
    const QJsonObject& report,
    bool wasPaused,
    bool wasCancelled,
    bool stale,
    std::size_t observedGpuCalls,
    std::size_t observedGpuSeeds,
    int observedOpenmpWorkers)
{
    const auto execObj = report.value("workflow_execution").toObject();
    const std::size_t gpuCalls = std::max(observedGpuCalls,
        std::size_t(std::max(0.0, execObj.value("gpu_calls").toDouble())));
    const std::size_t gpuSeeds = std::max(observedGpuSeeds,
        std::size_t(std::max(0.0, execObj.value("gpu_seeds").toDouble())));
    const int openmpWorkers = std::max(observedOpenmpWorkers,
        std::max(execObj.value("openmp_workers").toInt(), execObj.value("openmp_worker_capacity").toInt()));
    const QString metrics = formatExecutionMetrics(gpuCalls, gpuSeeds, openmpWorkers);

    if(stale) {
        return {false, false, QStringLiteral("场景已变更，优化已终止。")};
    }
    if(wasPaused) {
        return {false, true, QStringLiteral("优化已暂停，已保留检查点与最新轨迹（%1）。可点击“继续优化”在当前基础上继续，或点击“导出轨迹…”。").arg(metrics)};
    }
    if(wasCancelled || report.value("cancelled").toBool()) {
        return {false, true, QStringLiteral("优化已停止，已保留当前最新轨迹（%1）。可点击“导出轨迹…”或“继续优化”。").arg(metrics)};
    }
    if(report.value("outcome").toString() == QStringLiteral("best_available")) {
        const int remIntervals = report.value("collision_intervals").toInt();
        const int remSamples = report.value("collision_samples").toInt();
        if(report.value("final_review_completed").toBool()) {
            return {false, true, QStringLiteral("优化完成，已保留本次搜索的最优轨迹（CNTv2 复核剩余 %1 个碰撞区间 / %2 帧）。可导出轨迹。")
                .arg(remIntervals).arg(remSamples)};
        }
        return {false, true, QStringLiteral("当前最优轨迹待碰撞复核（剩余 %1 个碰撞区间 / %2 个碰撞采样点 · %3）。可点击“继续优化”或“导出轨迹…”。")
            .arg(remIntervals).arg(remSamples).arg(metrics)};
    }
    if(!isQualifiedReport(report)) {
        const QString detail = extractFailureSummary(report);
        const QString msg = detail.isEmpty()
            ? QStringLiteral("保留当前可用轨迹，待碰撞复核（%1）。可继续优化或导出。").arg(metrics)
            : QStringLiteral("复核中断，保留当前可用轨迹（%1）。具体原因见任务报告，可继续优化或导出。").arg(metrics);
        return {false, true, msg};
    }
    const int pointCount = report.value("repaired_request").toObject().value("points").toArray().size();
    const bool cntReview=report.value("sampling_mode").toString()==QStringLiteral("cnt_v2");
    return {true, false, (cntReview
        ? QStringLiteral("优化完成，已保留本次搜索的最优轨迹（共 %1 个控制点 · CNTv2 4 ms 复核无碰撞 · %2）。可导出轨迹。")
        : QStringLiteral("碰撞优化通过并已入库（共 %1 个控制点 · 1 mm 独立复核无碰撞 · %2）。可直接点击“导出轨迹…”。"))
        .arg(pointCount).arg(metrics)};
}

rws_native_program::TrajectoryConfiguration CollisionOptimizationService::resolveFanucConfiguration(
    const simulation_project::ProjectDocument& document,
    const std::filesystem::path& basePath,
    const QString& robotId,
    const QJsonArray& jointNames)
{
    for(const auto& robot : document.robots) {
        if(robot.id != robotId.toStdString()) continue;
        QString source = utf8(robot.sourcePath);
        if(QFileInfo(source).isRelative()) {
            source = QDir(utf8(basePath.u8string())).filePath(source);
        }
        const auto sha256Hex = [](const QString& filePath) {
            QFile file(filePath);
            return file.open(QIODevice::ReadOnly)
                ? QCryptographicHash::hash(file.readAll(), QCryptographicHash::Sha256).toHex()
                : QByteArray{};
        };
        const QByteArray modelHash = sha256Hex(source);
        const QByteArray couplingHash = sha256Hex(source + QStringLiteral(".joint-coupling.json"));
        QStringList joints;
        for(const auto& item : jointNames) joints << item.toString();
        const bool original = modelHash == "61d1ca9169278b31bcd16ef155a307b9e57cab7322e3dd48e175dfc0a4d931a4" &&
            couplingHash == "4fd9f9a306263816d3ff0752587b5d7e9784f590abadb9228d4e7b0babfd26bc" &&
            joints == QStringList{"J1", "J2", "J3", "J4", "J5", "J6"};
        const bool industrial = modelHash == "4d7c2cdd15cbcd05ce2b9b7c406f710a965d6bf01598f23163a6b059e2a7738e" &&
            couplingHash == "58df4d52bbfbdc2f4336c1e9986aae4923655aa9a0e79627ff51302f2a50602c" &&
            joints == QStringList{"joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};
        if(original || industrial) return m710ControllerConfiguration;
    }
    return {};
}

QJsonObject CollisionOptimizationService::attachVerifiedSolutions(
    const CollisionOptimizationPreparedJob& job,
    QJsonObject record,
    const QJsonObject& report)
{
    auto points = record.value("points").toArray();
    const auto finalControls = report.value("final_control_report").toObject();
    const bool cntReview=report.value("sampling_mode").toString()==QStringLiteral("cnt_v2");
    const auto layersArray = finalControls.value("candidate_layers").toArray();
    QHash<int, QJsonObject> layersByIndex;
    for(const auto& item : layersArray) {
        const auto obj = item.toObject();
        layersByIndex.insert(obj.value("point_index").toInt(-1), obj);
    }
    const auto joints = job.request.value("joint_names").toArray();
    const auto configResolver = resolveFanucConfiguration(job.scene, job.base, job.robotId, joints);

    for(int i = 0; i < points.size(); ++i) {
        auto point = points[i].toObject();
        point.remove("robot_solution");
        if(point.contains("spray")) {
            point["spray_distance_mm"] = point.value("spray").toObject().value("distance_mm");
        }
        const auto layer = layersByIndex.value(i);
        for(const auto& candVal : layer.value("candidates").toArray()) {
            const auto cand = candVal.toObject();
            const bool valid=cand.value("valid").toBool() && cand.value("rejection").toString().isEmpty();
            if(!valid && !(cntReview && cand.value("ik_valid").toBool())) continue;
            const auto qArr = cand.value("q_rad").toArray();
            std::vector<double> qVec;
            if(!parseFiniteSixJoints(qArr, qVec)) continue;
            if(!cntReview && cand.contains("native_fk_tcp_pose")) {
                const auto fkPose = cand.value("native_fk_tcp_pose").toObject();
                if(fkPose.value("position_m").toArray().size() == 3 &&
                    fkPose.value("quaternion_xyzw").toArray().size() == 4) {
                    point["position_m"] = fkPose.value("position_m");
                    point["quaternion_xyzw"] = fkPose.value("quaternion_xyzw");
                }
            }
            QJsonObject solution{
                {"q_rad", qArr},
                {"status", valid ? QStringLiteral("point_passed") : QStringLiteral("ik_only")},
                {"native_fk_pose_schema", 1},
                {"native_fk_pose_status", QStringLiteral("present")},
                {"native_fk_pose_source", QStringLiteral("native_robot_model_fk")},
                {"native_fk_pose_frame", record.value("frame").toString(QStringLiteral("user"))}
            };
            if(cand.contains("native_fk_tcp_pose")) {
                solution["native_fk_tcp_pose"] = cand.value("native_fk_tcp_pose");
            }
            if(configResolver) {
                const QString fanucCfg = utf8(configResolver(qVec));
                solution["fanuc_configuration"] = fanucCfg;
                auto src = point.value("source").toObject();
                if(src.value("configuration").toString().isEmpty()) {
                    src["configuration"] = fanucCfg;
                    point["source"] = src;
                }
            }
            point["robot_solution"] = solution;
            break;
        }
        points[i] = point;
    }
    record["points"] = points;
    return record;
}

QString CollisionOptimizationService::buildCommittedTrajectory(
    const CollisionOptimizationPreparedJob& job,
    const QJsonObject& report,
    simulation_project::ProjectExtensionDesc& outExtension,
    bool intermediate)
{
    if(!intermediate && !isQualifiedReport(report)) {
        throw std::runtime_error("原生最终独立复核未通过，轨迹不能作为合格结果入库。");
    }
    const auto repaired = report.value("repaired_request").toObject();
    const bool cntReview=report.value("sampling_mode").toString()==QStringLiteral("cnt_v2");
    auto points = repaired.value("points").toArray();
    if(intermediate && points.isEmpty()) {
        const auto latest = readJsonFileIfValid(job.directory / "collision-workflow-latest-trajectory.json");
        if(latest.value("review_complete").toBool()) points = latest.value("points").toArray();
        if(points.isEmpty()) points = readJsonFileIfValid(job.directory / "collision-workflow-native-checkpoint.json")
            .value("points").toArray();
        if(points.isEmpty()) points = latest.value("points").toArray();
        if(points.isEmpty()) points = job.request.value("points").toArray();
    }
    if(points.isEmpty()) throw std::runtime_error("没有可保存的轨迹点。");

    auto output = job.source;
    for(const auto* key : {"native_fk_pose_complete", "native_fk_tcp_poses", "validation_policy", "validation_scope"}) {
        output.remove(key);
    }
    for(const auto* key : {"robot_id", "joint_names", "frame", "pose_scoring", "collision_spray_settings",
        "spray_distance_adjustment_range_mm", "transition_forward_axis", "collision_endpoints", "ls_export_cnt",
        "point_search_rounds", "point_search_step_angle_deg", "point_search_step_distance_mm", "point_search_roll_step_deg"}) {
        if(job.request.contains(key)) output[key] = job.request[key];
    }
    auto resultSpray = job.request.value("collision_spray_settings").toObject();
    resultSpray["input_kind"] = QStringLiteral("preserve");
    output["collision_spray_settings"] = resultSpray;
    output.remove("collision_pair_keys");
    output.remove("detector_ids");
    output["points"] = points;
    output["source_trajectory_id"] = job.trajectory;
    output["collision_review_passed"] = !intermediate;
    output.remove("preview_only");
    if(intermediate) {
        for(const auto* key : {"collision_clearance_policy", "collision_review_scope",
            "qualified", "success", "final_review_passed", "validation_status", "candidate_layers"}) {
            output.remove(key);
        }
        output["validation_status"] = QStringLiteral("candidate_unverified");
    } else {
        output.remove("validation_status");
        output["validation_policy"] = cntReview ? QStringLiteral("cnt_v2_4ms_collision_only_v1") :
            QStringLiteral("collision_only_1mm_v1");
        output["collision_clearance_policy"] = QJsonObject{
            {"version", 1},
            {"enabled", cntReview ? QJsonValue(false) : repaired.value("minimum_clearance_enabled")},
            {"minimum_m", cntReview ? QJsonValue(0.) : repaired.value("minimum_clearance_m")},
            {"comparison", QStringLiteral("strictly_greater")}
        };
        output["collision_review_scope"] = report.value("validation_scope");
        output = attachVerifiedSolutions(job, std::move(output), report);
    }

    const QString baseLabel = job.source.value("display_name").toString(
        job.source.value("name").toString(job.trajectory));
    const QString qualifiedSuffix = QStringLiteral(" · 碰撞复核通过");
    const QString intermediateSuffix = QStringLiteral(" · 优化中间轨迹（待复核）");
    const QString bestSuffix = QStringLiteral(" · 当前最优轨迹（待碰撞复核）");
    const QString residualSuffix = QStringLiteral(" · 当前最优轨迹（CNTv2 复核有残留碰撞）");
    const QString pendingSuffix = report.value("cancelled").toBool() ? intermediateSuffix :
        report.value("final_review_completed").toBool() ? residualSuffix : bestSuffix;
    QString label = baseLabel;
    if(label.endsWith(qualifiedSuffix)) label.chop(qualifiedSuffix.size());
    if(label.endsWith(intermediateSuffix)) label.chop(intermediateSuffix.size());
    if(label.endsWith(bestSuffix)) label.chop(bestSuffix.size());
    if(label.endsWith(residualSuffix)) label.chop(residualSuffix.size());
    output["display_name"] = label + (intermediate ? pendingSuffix : qualifiedSuffix);

    const auto id = QStringLiteral("rws.trajectory.") + QUuid::createUuid().toString(QUuid::WithoutBraces);
    output["library_id"] = id.mid(int(sizeof("rws.trajectory.") - 1));
    simulation_project::ProjectDocument candidate;
    rws_native_program::appendRunTrajectoryRecord(candidate, id.toStdString(), output);
    outExtension = candidate.extensions.front();
    return id;
}

bool CollisionOptimizationService::hasExportableTrajectory(
    const simulation_project::ProjectDocument& document,
    const QString& selectedTrajectory,
    const CollisionOptimizationPreparedJob* latestJob)
{
    const bool matchesJob = latestJob && !latestJob->directory.empty() &&
        (selectedTrajectory.isEmpty() || latestJob->trajectory == selectedTrajectory ||
            (!latestJob->committedTrajectory.isEmpty() && latestJob->committedTrajectory == selectedTrajectory));
    if(matchesJob) {
        if(std::filesystem::exists(latestJob->directory / "collision-workflow-latest-trajectory.json") ||
            std::filesystem::exists(latestJob->directory / "collision-workflow-native-checkpoint.json") ||
            !latestJob->source.value("points").toArray().isEmpty()) {
            return true;
        }
    }
    return !readTrajectory(document, selectedTrajectory).value("points").toArray().isEmpty();
}

CollisionOptimizationExportResult CollisionOptimizationService::exportTrajectoryToFile(
    const QString& targetFilePath,
    const QString& format,
    const simulation_project::ProjectDocument& currentScene,
    const std::filesystem::path& basePath,
    const CollisionOptimizationParams& params,
    const QString& selectedRobotFallback,
    const CollisionOptimizationPreparedJob* latestJob,
    const QJsonObject& lastReport)
{
    QJsonObject exportRecord;
    QJsonObject validationSummary;
    QByteArray archiveBytes;
    bool isQualified = false;
    simulation_project::ProjectDocument referenceScene = currentScene;
    QString robotId = resolveRobotForTrajectory(currentScene, params.trajectory, selectedRobotFallback);
    QJsonArray jointNames;

    const bool useJob = latestJob && !latestJob->directory.empty() &&
        (params.trajectory.isEmpty() || latestJob->trajectory == params.trajectory ||
            (!latestJob->committedTrajectory.isEmpty() && latestJob->committedTrajectory == params.trajectory));

    if(useJob) {
        referenceScene = latestJob->scene;
        robotId = latestJob->robotId;
        jointNames = latestJob->request.value("joint_names").toArray();
        archiveBytes = readRawFileIfPresent(latestJob->directory / "free.oringe.txt");

        isQualified = isQualifiedReport(lastReport);
        if(isQualified || lastReport.value("final_review_completed").toBool()) {
            exportRecord = latestJob->source;
            exportRecord["frame"] = latestJob->request.value("frame").toString(QStringLiteral("user"));
            exportRecord["points"] = lastReport.value("repaired_request").toObject().value("points").toArray();
            validationSummary = lastReport;
            if(isQualified)
                exportRecord = attachVerifiedSolutions(*latestJob, std::move(exportRecord), lastReport);
        } else {
            const QJsonObject latestSnap = readJsonFileIfValid(latestJob->directory / "collision-workflow-latest-trajectory.json");
            const QJsonObject checkpoint = readJsonFileIfValid(latestJob->directory / "collision-workflow-native-checkpoint.json");
            const QJsonObject repaired = lastReport.value("repaired_request").toObject();

            exportRecord = latestJob->source;
            exportRecord["frame"] = latestJob->request.value("frame").toString(QStringLiteral("user"));
            QJsonArray latestPoints = lastReport.value("cancelled").toBool()
                ? repaired.value("points").toArray() : latestSnap.value("points").toArray();
            if(latestPoints.isEmpty()) latestPoints = latestSnap.value("points").toArray();
            if(latestPoints.isEmpty()) latestPoints = repaired.value("points").toArray();
            if(latestPoints.isEmpty()) latestPoints = checkpoint.value("points").toArray();
            if(latestPoints.isEmpty()) latestPoints = latestJob->request.value("points").toArray();
            exportRecord["points"] = latestPoints;

            validationSummary = latestSnap.value("validation_summary").toObject();
            if(validationSummary.isEmpty()) {
                validationSummary = checkpoint.value("collision_workflow_state").toObject()
                    .value("last_validation_summary").toObject();
            }
            if(validationSummary.isEmpty() && !lastReport.isEmpty()) {
                for(const char* key : {"collision_intervals", "collision_samples", "unknown_samples", "ik_failed_samples"}) {
                    if(lastReport.contains(QLatin1String(key))) {
                        validationSummary[QLatin1String(key)] = lastReport.value(QLatin1String(key));
                    }
                }
            }
        }
    } else {
        exportRecord = readTrajectory(currentScene, params.trajectory);
        if(exportRecord.isEmpty()) throw std::runtime_error("当前没有可导出的轨迹。");
        jointNames = exportRecord.value("joint_names").toArray();
        isQualified = exportRecord.value("collision_review_passed").toBool(false);
    }

    if(jointNames.isEmpty() && !robotId.isEmpty()) {
        simulation_runtime::ProjectSimulationRuntime runtime;
        if(runtime.loadProject(referenceScene, basePath).success) {
            if(const auto* actual = runtime.robot(robotId.toStdString())) {
                std::vector<QString> names(actual->model.dof());
                for(const auto& j : actual->model.joints) {
                    if(j.dofIndex >= 0 && static_cast<std::size_t>(j.dofIndex) < names.size()) {
                        names[j.dofIndex] = utf8(j.name);
                    }
                }
                for(const auto& n : names) jointNames.append(n);
            }
        }
    }

    const auto resolver = resolveFanucConfiguration(referenceScene, basePath, robotId, jointNames);
    const rws_native_program::TrajectoryExportCnt cnt{true, params.middleCnt, params.transitionCnt};
    const QString programStem = QFileInfo(targetFilePath).completeBaseName();
    const QByteArray bytes = exportCollisionTrajectoryContent(
        exportRecord, format, programStem, resolver, cnt, isQualified, validationSummary, archiveBytes);

    writeBytesAtomically(toFsPath(targetFilePath), bytes);
    return {targetFilePath, exportRecord.value("points").toArray().size(), isQualified};
}

} // namespace rws_native_planning
