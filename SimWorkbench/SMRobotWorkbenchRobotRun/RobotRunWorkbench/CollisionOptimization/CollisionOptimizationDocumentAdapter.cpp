#include "CollisionOptimizationDocumentAdapter.h"

#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerDocumentController.h"
#include "RobotQtViewerSelectionModel.h"
#include "RobotQtViewerViewportPorts.h"
#include "UserCoordinateFrame.h"
#include <SimulationProject/RuntimePaths.h>
#include <SimulationRuntime/ProjectSimulationRuntime.h>
#include <QStringList>
#include <QObject>
#include <cmath>
#include <stdexcept>

namespace robot_qt_viewer {
namespace {
using Service = rws_native_planning::CollisionOptimizationService;
}

CollisionOptimizationDocumentAdapter::CollisionOptimizationDocumentAdapter(
    RobotQtViewerDocumentContext& context)
    : m_context(context)
{
}

std::filesystem::path CollisionOptimizationDocumentAdapter::projectPath() const
{
    return m_context.projectSession().path();
}

std::filesystem::path CollisionOptimizationDocumentAdapter::base() const
{
    const auto project = projectPath();
    return project.empty() ? simulation_project::RuntimePaths::applicationRoot() : project.parent_path();
}

QString CollisionOptimizationDocumentAdapter::selectedRobotFallback() const
{
    return m_context.selectionModel().state().robotId;
}

simulation_project::ProjectDocument CollisionOptimizationDocumentAdapter::snapshot() const
{
    auto scene = m_context.document();
    synchronizeUserCoordinateFrame(scene, m_context.motionPlanningViewport());
    return scene;
}

std::vector<double> CollisionOptimizationDocumentAdapter::readLiveJointValues(
    const QString& robotId,
    const simulation_project::ProjectDocument& scene) const
{
    auto* viewport = m_context.motionPlanningViewport();
    if(!viewport || robotId.isEmpty()) return {};

    QStringList jointNames;
    const auto recordJoints = Service::readTrajectory(scene, Service::activeTrajectoryId(scene))
        .value("joint_names").toArray();
    for(const auto& item : recordJoints) jointNames.append(item.toString());
    if(jointNames.size() != 6) {
        jointNames.clear();
        simulation_runtime::ProjectSimulationRuntime runtime;
        if(runtime.loadProject(scene, base()).success) {
            if(const auto* actual = runtime.robot(robotId.toStdString())) {
                std::vector<QString> ordered(actual->model.dof());
                for(const auto& j : actual->model.joints) {
                    if(j.dofIndex >= 0 && static_cast<std::size_t>(j.dofIndex) < ordered.size()) {
                        ordered[static_cast<std::size_t>(j.dofIndex)] = QString::fromStdString(j.name);
                    }
                }
                for(const auto& name : ordered) jointNames.append(name);
            }
        }
    }
    if(jointNames.size() != 6) return {};

    std::vector<double> values;
    values.reserve(6);
    for(const QString& name : jointNames) {
        bool ok = false;
        const double v = viewport->robotJointValue(robotId, name, &ok);
        if(!ok || !std::isfinite(v)) return {};
        values.push_back(v);
    }
    return values;
}

QVector<CollisionOptimizationChoice> CollisionOptimizationDocumentAdapter::trajectories() const
{
    return Service::listTrajectories(m_context.document());
}

QString CollisionOptimizationDocumentAdapter::activeTrajectory() const
{
    return Service::activeTrajectoryId(m_context.document());
}

QString CollisionOptimizationDocumentAdapter::robotForTrajectory(const QString& id) const
{
    return Service::resolveRobotForTrajectory(m_context.document(), id, selectedRobotFallback());
}

QVector<CollisionOptimizationEndpoint> CollisionOptimizationDocumentAdapter::endpoints(const QString& id) const
{
    const auto& doc = m_context.document();
    const QString robot = Service::resolveRobotForTrajectory(doc, id, selectedRobotFallback());
    QStringList viewportLinks;
    if(auto* viewport = m_context.collisionViewport(); viewport && !robot.isEmpty()) {
        for(const auto& link : viewport->robotCollisionSummary(robot).links) {
            viewportLinks.append(QString::fromStdString(link.linkName));
        }
    }
    return Service::buildEndpoints(doc, base(), id, selectedRobotFallback(), viewportLinks);
}

CollisionOptimizationOptions CollisionOptimizationDocumentAdapter::defaults(const QString& id) const
{
    return Service::inferDefaults(m_context.document(), id, true);
}

bool CollisionOptimizationDocumentAdapter::syncCollisionEnvironment(
    const CollisionOptimizationOptions& options, QString* error) const
{
    auto* viewport = m_context.collisionViewport();
    if(!viewport) {
        if(error) *error = QObject::tr("碰撞检测视图未就绪");
        return false;
    }
    try {
        bool hasValidPairSet = false;
        const auto envScene = Service::buildCollisionEnvironmentScene(
            snapshot(), options, selectedRobotFallback(), &hasValidPairSet);
        if(!hasValidPairSet) {
            if(error) *error = QObject::tr("请同时选择 A 组和 B 组碰撞对象");
            return false;
        }
        if(!viewport->rebuildCollisionDetectorsFromDocument(envScene)) {
            if(error) *error = QObject::tr("无法建立碰撞检测器");
            return false;
        }
        viewport->setCollisionQueriesEnabled(true);
        if(!viewport->collisionQueriesEnabled()) {
            if(error) *error = QObject::tr("碰撞查询未能启动");
            return false;
        }
        const QString detId = QString::fromLatin1(Service::detectorId());
        if(!viewport->setActiveCollisionDetector(detId)) {
            if(error) *error = QObject::tr("碰撞检测器未能激活");
            return false;
        }
        viewport->setVirtualBafflesVisible(options.virtualBafflesVisible);
        if(options.clearanceEnabled) viewport->refreshCollisionDetectorNearest(detId);
        return true;
    } catch(const std::exception& ex) {
        if(error) *error = QString::fromUtf8(ex.what());
        return false;
    }
}

void CollisionOptimizationDocumentAdapter::clearCollisionEnvironment(bool restoreProjectDetectors) const
{
    if(auto* viewport = m_context.collisionViewport()) {
        viewport->setCollisionQueriesEnabled(false);
        if(restoreProjectDetectors && !viewport->rebuildCollisionDetectorsFromDocument(m_context.document())) {
            viewport->removeCollisionDetector(QString::fromLatin1(Service::detectorId()));
        }
        viewport->setVirtualBafflesVisible(false);
    }
}

bool CollisionOptimizationDocumentAdapter::previewSpray(
    const CollisionOptimizationOptions& draft, const QJsonObject& layers, QString& error) const
{
    try {
        auto record = Service::buildSprayPreview(Service::readTrajectory(m_context.document(), draft.trajectory), draft);
        if(record.isEmpty()) {
            error = QObject::tr("轨迹没有有效的预览点");
            return false;
        }
        record.insert("preview_layers", layers);
        return previewTrajectoryRecord(record, true, error);
    } catch(const std::exception& ex) {
        error = QString::fromUtf8(ex.what());
        return false;
    }
}

void CollisionOptimizationDocumentAdapter::previewSprayCenter(const std::optional<Eigen::Vector3d>& center) const
{
    if(auto* viewport = m_context.motionPlanningViewport()) {
        viewport->setCollisionSprayCenter(center.value_or(Eigen::Vector3d::Zero()), center.has_value());
    }
}

bool CollisionOptimizationDocumentAdapter::previewTrajectory(const QString& id, bool active, QString& error) const
{
    return previewTrajectoryRecord(active ? Service::readTrajectory(m_context.document(), id) : QJsonObject{}, active, error);
}

bool CollisionOptimizationDocumentAdapter::previewTrajectoryRecord(const QJsonObject& record, bool active, QString& error) const
{
    auto* viewport = m_context.motionPlanningViewport();
    return !viewport || viewport->setWorkbenchTrajectoryPreview(active ? record : QJsonObject{}, active, error);
}

bool CollisionOptimizationDocumentAdapter::previewTcpAxis(const QString& id, const QString& axis, QString& error) const
{
    auto* viewport = m_context.motionPlanningViewport();
    return !viewport || viewport->previewWorkbenchTcpAxis(axis, axis.isEmpty() ? QString{} : robotForTrajectory(id), error);
}

void CollisionOptimizationDocumentAdapter::previewCandidateJoints(
    const CollisionOptimizationJobInput& input, const std::vector<double>& joints) const
{
    auto* viewport = m_context.motionPlanningViewport();
    if(!viewport || input.robotId.isEmpty() || joints.size() != input.jointNames.size() || joints.empty()) return;
    viewport->setRobotJointValues(input.robotId, input.jointNames, joints);
}

void CollisionOptimizationDocumentAdapter::restoreInitialJoints(const CollisionOptimizationJobInput& input) const
{
    auto* viewport = m_context.motionPlanningViewport();
    if(!viewport || input.robotId.isEmpty() || input.initialJointValues.size() != input.jointNames.size() ||
        input.initialJointValues.empty()) {
        return;
    }
    viewport->setRobotJointValues(input.robotId, input.jointNames, input.initialJointValues);
}

CollisionOptimizationImportSummary CollisionOptimizationDocumentAdapter::importTrajectoryFile(
    const QString& filename, const QString& preferredRobot)
{
    auto prepared = Service::prepareTrajectoryImport(filename, preferredRobot);
    auto& controller = m_context.documentController();
    const auto result = controller.appendRunTrajectory(
        QStringLiteral("collisionOptimizationImport"), controller.revision(), prepared.extension);
    if(!result.success || !result.changed) throw std::runtime_error(result.message.toStdString());
    return prepared;
}

QString CollisionOptimizationDocumentAdapter::importTrajectory(QJsonObject record,
    const QString& filename, const QString& robot)
{
    auto prepared = Service::prepareTrajectoryRecordImport(std::move(record), filename, robot);
    auto& controller = m_context.documentController();
    const auto result = controller.appendRunTrajectory(
        QStringLiteral("collisionOptimizationImport"), controller.revision(), prepared.extension);
    if(!result.success || !result.changed) throw std::runtime_error(result.message.toStdString());
    return prepared.id;
}

CollisionOptimizationJobInput CollisionOptimizationDocumentAdapter::prepare(
    const CollisionOptimizationOptions& options) const
{
    auto scene = snapshot();
    const QString robotId = Service::resolveRobotForTrajectory(scene, options.trajectory, selectedRobotFallback());
    const auto liveQ = readLiveJointValues(robotId, scene);
    return Service::prepareJob(std::move(scene), base(), projectPath(), options, selectedRobotFallback(), liveQ);
}

CollisionOptimizationJobInput CollisionOptimizationDocumentAdapter::prepareContinuation(
    const CollisionOptimizationOptions& options,
    const CollisionOptimizationJobInput* previous,
    const QJsonObject& lastReport) const
{
    auto scene = snapshot();
    const QString robotId = Service::resolveRobotForTrajectory(scene, options.trajectory, selectedRobotFallback());
    const auto liveQ = readLiveJointValues(robotId, scene);
    return Service::prepareContinuationJob(
        std::move(scene), base(), projectPath(), options, selectedRobotFallback(), liveQ, previous, lastReport);
}

bool CollisionOptimizationDocumentAdapter::matches(const CollisionOptimizationJobInput& input) const
{
    return Service::matchesJobInputs(snapshot(), projectPath(), input);
}

bool CollisionOptimizationDocumentAdapter::matchesSceneOnly(const CollisionOptimizationJobInput& input) const
{
    return Service::matchesSceneGeometryOnly(snapshot(), projectPath(), input);
}

QString CollisionOptimizationDocumentAdapter::commit(const CollisionOptimizationJobInput& input,
    const QJsonObject& report, bool intermediate)
{
    auto& controller = m_context.documentController();
    const auto expected = controller.revision();
    if(!matchesSceneOnly(input)) {
        throw std::runtime_error("碰撞优化期间场景已发生变更，结果未入库。");
    }
    simulation_project::ProjectExtensionDesc extension;
    const QString id = Service::buildCommittedTrajectory(input, report, extension, intermediate);
    const auto result = controller.appendRunTrajectory(
        QStringLiteral("collisionOptimization"), expected, extension, true);
    if(!result.success || !result.changed) throw std::runtime_error(result.message.toStdString());
    return id;
}

bool CollisionOptimizationDocumentAdapter::hasExportableTrajectory(
    const QString& selectedTrajectory,
    const CollisionOptimizationJobInput* latestJob) const
{
    return Service::hasExportableTrajectory(m_context.document(), selectedTrajectory, latestJob);
}

CollisionOptimizationExportOutcome CollisionOptimizationDocumentAdapter::exportTrajectoryToFile(
    const QString& targetFilePath,
    const QString& format,
    const CollisionOptimizationOptions& options,
    const CollisionOptimizationJobInput* latestJob,
    const QJsonObject& lastReport) const
{
    return Service::exportTrajectoryToFile(
        targetFilePath, format, snapshot(), base(), options, selectedRobotFallback(), latestJob, lastReport);
}

} // namespace robot_qt_viewer
