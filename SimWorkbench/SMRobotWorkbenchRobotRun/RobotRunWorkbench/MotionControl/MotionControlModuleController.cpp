#include "MotionControlModuleController.h"

#include "CollisionResultDocumentFacade.h"
#include "CollisionResultsWidget.h"
#include "MotionControlWidget.h"
#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerDocumentController.h"
#include "RobotQtViewerViewportPorts.h"
#include "UserCoordinateFrame.h"

#include <SimulationProject/ProjectDocument.h>
#include <SimulationProject/ProjectDocumentService.h>
#include <RobotRuntime/RobotRunService.h>
#include <MotionPlanningCore/MotionPlanning.h>
#include <ProjectMotionPlanning/TrajectoryInverseKinematics.h>
#include <SimulationProject/RuntimePaths.h>
#include <QThreadPool>
#include <QRunnable>
#include <chrono>
#include <future>
#include <stdexcept>
#include <ProjectMotionPlanning/FanucProgramSampling.h>

#include <algorithm>
#include <cstddef>
#include <vector>

namespace
{
    constexpr double kPi = 3.14159265358979323846;
    constexpr qint64 kCollisionResultsRefreshIntervalMs = 100;

    bool isRevoluteJointType(const QString& jointType)
    {
        return jointType.compare(QStringLiteral("revolute"), Qt::CaseInsensitive) == 0 ||
            jointType.compare(QStringLiteral("continuous"), Qt::CaseInsensitive) == 0;
    }

    double toDegrees(double radians)
    {
        return radians * 180.0 / kPi;
    }

    double toRadians(double degrees)
    {
        return degrees * kPi / 180.0;
    }

    simulation_project::JointValueDesc makeJointValue(const QString& jointName, double value)
    {
        simulation_project::JointValueDesc jointValue;
        jointValue.jointName = jointName.toStdString();
        jointValue.value = value;
        return jointValue;
    }

    bool sameJointValues(
        const std::vector<simulation_project::JointValueDesc>& lhs,
        const std::vector<simulation_project::JointValueDesc>& rhs)
    {
        if(lhs.size() != rhs.size()) {
            return false;
        }
        for(std::size_t index = 0; index < lhs.size(); ++index) {
            if(lhs[index].jointName != rhs[index].jointName ||
                lhs[index].value != rhs[index].value) {
                return false;
            }
        }
        return true;
    }
}

namespace robot_qt_viewer
{
    MotionControlModuleController::MotionControlModuleController(
        MotionControlWidget& widget,
        RobotQtViewerDocumentContext& context,
        robotruntime::IRobotRunService& runService,
        QObject* parent)
        : QObject(parent)
        , m_widget(widget)
        , m_context(context)
        , m_runService(runService)
    {
        connect(&m_widget, &MotionControlWidget::jointDisplayValueChanged,
            this, &MotionControlModuleController::handleJointDisplayValueChanged);
        connect(&m_widget, &MotionControlWidget::robotSelectionChanged,
            this, &MotionControlModuleController::handleRobotSelectionChanged);
        connect(&m_widget, &MotionControlWidget::autoMotionChanged,
            this, &MotionControlModuleController::handleAutoMotionChanged);
        connect(&m_widget, &MotionControlWidget::applyInitialPoseRequested,
            this, &MotionControlModuleController::applyCurrentPoseAsInitial);
        connect(&m_widget, &MotionControlWidget::collisionDetectorSelectionChanged,
            this, &MotionControlModuleController::handleCollisionDetectorSelectionChanged);
        connect(&m_widget, &MotionControlWidget::collisionMonitoringChanged,
            this, &MotionControlModuleController::handleCollisionMonitoringChanged);
        connect(&m_widget, &MotionControlWidget::collisionGeometryVisibilityChanged,
            this, &MotionControlModuleController::handleCollisionGeometryVisibilityChanged);
        connect(&m_widget, &MotionControlWidget::freeformTrajectoryRequested,
            this, [this] { importFreeformTrajectory(true); });
        connect(&m_widget, &MotionControlWidget::referencePathVisibilityChanged, this, [this](bool visible) {
            m_showReferencePath = visible;
            updateTrajectoryPreview();
        });
        connect(&m_widget, &MotionControlWidget::trajectoryImportRequested,
            this, &MotionControlModuleController::importTrajectoryFile);
        connect(&m_widget, &MotionControlWidget::trajectoryExportRequested,
            this, &MotionControlModuleController::exportTrajectoryFile);
        connect(&m_widget, &MotionControlWidget::placementSearchRequested,
            this, &MotionControlModuleController::findTrajectoryPlacement);
        connect(&m_widget, &MotionControlWidget::trajectoryOptimizationRequested,
            this, &MotionControlModuleController::optimizeTrajectory);
        connect(&m_widget, &MotionControlWidget::coordinatedExampleRequested,
            this, &MotionControlModuleController::addCoordinatedExample);
        connect(&m_widget, &MotionControlWidget::cylinderRasterRequested,
            this, &MotionControlModuleController::prepareCylinderRaster);
        m_playbackTimer.setTimerType(Qt::PreciseTimer);
        connect(&m_widget, &MotionControlWidget::tcpTraceVisibilityChanged, this, [this](bool visible) {
            m_tcpTraceVisible = visible;
            updateTcpTrace();
        });
        connect(&m_widget, &MotionControlWidget::trajectorySelectionChanged, this, [this] {
            clearCylinderVisuals();
            cancelPreparation();
            if(m_playbackTimer.isActive()) {
                m_playbackTimer.stop();
                m_runService.pauseTrajectory();
            }
            if(auto* view = m_context.motionPlanningViewport(); m_workbenchActive && view) {
                view->clearEndEffectorTrace();
            }
            updateTrajectoryStatus();
            updateTrajectoryPreview();
        });
        connect(&m_widget, &MotionControlWidget::trajectorySamplingChanged, this, [this] {
            cancelPreparation();
            m_playbackTimer.stop();
            m_runService.stopTrajectory();
            m_trajectoryNeedsReload = true;
            m_widget.setTrajectoryStatus(tr("Load the selected trajectory to apply playback settings."));
        });
        connect(&m_playbackTimer, &QTimer::timeout, this, &MotionControlModuleController::tickTrajectory);
        connect(&m_widget, &MotionControlWidget::trajectoryLoadRequested,
            this, &MotionControlModuleController::loadTrajectory);
        connect(&m_widget, &MotionControlWidget::trajectoryStartRequested,
            this, &MotionControlModuleController::startTrajectory);
        connect(&m_widget, &MotionControlWidget::trajectoryPauseRequested,
            this, &MotionControlModuleController::pauseTrajectory);
        connect(&m_widget, &MotionControlWidget::trajectoryStopRequested,
            this, &MotionControlModuleController::stopTrajectory);
        connect(&m_widget, &MotionControlWidget::trajectoryStepRequested,
            this, &MotionControlModuleController::stepTrajectory);
    }

    bool MotionControlModuleController::isUpdating() const
    {
        return m_updating;
    }

    QStringList MotionControlModuleController::movableJoints(const QString& robotId) const
    {
        return m_robotMovableJoints.value(robotId);
    }

    void MotionControlModuleController::setAutoMotionChecked(bool checked)
    {
        if(!m_selectedRobotId.isEmpty()) {
            AutoMotionState state = m_autoMotionStates.value(m_selectedRobotId);
            state.enabled = checked;
            m_autoMotionStates[m_selectedRobotId] = state;
        }
        m_widget.setAutoMotionChecked(checked);
    }

    void MotionControlModuleController::setRobotRuntime(
        const QString& robotId,
        const QStringList& movableJoints,
        const QStringList& movableJointTypes)
    {
        m_robotMovableJoints[robotId] = movableJoints;
        m_robotMovableJointTypes[robotId] = movableJointTypes;
        if(!m_autoMotionStates.contains(robotId)) {
            m_autoMotionStates.insert(robotId, AutoMotionState{});
        }
        refreshRobotSelection();
        const QString targetRobotId = m_selectedRobotId.isEmpty()
            ? firstAvailableRobotId()
            : m_selectedRobotId;
        if(!targetRobotId.isEmpty()) {
            selectRobot(targetRobotId);
        }
    }

    void MotionControlModuleController::setCollisionDetailsWidget(CollisionResultsWidget* widget)
    {
        m_collisionDetailsWidget = widget;
        refreshCollisionResults(m_widget.currentCollisionDetectorId(), true);
    }

    void MotionControlModuleController::setWorkbenchActive(bool active)
    {
        if(m_workbenchActive == active) {
            return;
        }
        m_workbenchActive = active;
        if(!active) {
            clearCylinderVisuals();
            cancelPreparation();
            m_playbackTimer.stop();
        }
        m_collisionResultsRefreshTimer.invalidate();
        updateTcpTrace();
        updateTrajectoryPreview();
    }

    bool MotionControlModuleController::isWorkbenchActive() const
    {
        return m_workbenchActive;
    }

    void MotionControlModuleController::clearRuntime()
    {
        cancelPreparation();
        m_playbackTimer.stop();
        m_runService.stopTrajectory();
        stopAllAutoMotion();
        m_robotMovableJoints.clear();
        m_robotMovableJointTypes.clear();
        m_autoMotionStates.clear();
        refreshRobotSelection();
        selectRobot(QString());
    }

    void MotionControlModuleController::stopAllAutoMotion()
    {
        for(auto it = m_autoMotionStates.begin(); it != m_autoMotionStates.end(); ++it) {
            if(it.value().enabled) {
                m_runService.setAutoMotion(it.key().toStdString(), false, 0.0, 0.0);
                it.value().enabled = false;
            }
        }
        if(!m_selectedRobotId.isEmpty()) {
            const AutoMotionState state = m_autoMotionStates.value(m_selectedRobotId);
            m_widget.setAutoMotionControls(false, state.amplitude, state.speed);
        }
    }

    void MotionControlModuleController::selectRobot(const QString& robotId)
    {
        const QString nextRobotId = m_robotMovableJoints.contains(robotId) ? robotId : QString();
        if(nextRobotId != m_selectedRobotId) {
            clearCylinderVisuals();
            cancelPreparation();
            if(m_playbackTimer.isActive()) {
                m_playbackTimer.stop();
                m_runService.pauseTrajectory();
            }
        }
        m_selectedRobotId = nextRobotId;
        if(m_workbenchActive) updateTcpTrace();
        m_updating = true;
        m_widget.setRobotId(m_selectedRobotId);
        m_widget.setJoints(
            m_robotMovableJoints.value(m_selectedRobotId),
            m_robotMovableJointTypes.value(m_selectedRobotId));
        const AutoMotionState state = m_autoMotionStates.value(m_selectedRobotId);
        m_widget.setAutoMotionControls(state.enabled, state.amplitude, state.speed);
        m_updating = false;
        updateRowsFromScene();
        refreshTrajectories();
    }

    void MotionControlModuleController::updateRowsFromScene()
    {
        const bool hasRobot = !m_selectedRobotId.isEmpty();
        const QStringList joints = m_robotMovableJoints.value(m_selectedRobotId);
        const QStringList types = m_robotMovableJointTypes.value(m_selectedRobotId);
        const bool hasJoints = hasRobot && !joints.empty();
        m_updating = true;

        for(int i = 0; i < joints.size(); ++i) {
            const QString jointName = joints.at(i);
            const QString jointType = i < types.size() ? types.at(i) : QString();
            bool valueOk = false;
            double value = 0.0;
            if(hasRobot) {
                valueOk = m_runService.jointValue(
                    m_selectedRobotId.toStdString(),
                    jointName.toStdString(),
                    value);
            }

            const double displayValue = isRevoluteJointType(jointType) ? toDegrees(value) : value;
            m_widget.setJointDisplayValue(jointName, displayValue, valueOk);
        }

        m_widget.setMotionActionsEnabled(hasJoints);
        m_updating = false;
        updateCylinderVisuals();
    }

    void MotionControlModuleController::refreshCollisionMonitor()
    {
        IRobotQtViewerCollisionViewportPort* viewportServices = m_context.collisionViewport();
        const std::vector<CollisionRuntimeDetectorInfo> runtimeDetectors =
            viewportServices != nullptr
                ? viewportServices->collisionRuntimeDetectors()
                : std::vector<CollisionRuntimeDetectorInfo>();
        const bool collisionQueriesEnabled =
            viewportServices != nullptr && viewportServices->collisionQueriesEnabled();

        QVector<MotionControlWidget::CollisionDetectorItem> detectorItems;
        detectorItems.reserve(static_cast<int>(runtimeDetectors.size()));
        for(const CollisionRuntimeDetectorInfo& detector : runtimeDetectors) {
            MotionControlWidget::CollisionDetectorItem item;
            item.id = QString::fromStdString(detector.id);
            item.label = QString::fromStdString(detector.name.empty() ? detector.id : detector.name);
            item.enabled = detector.enabled && collisionQueriesEnabled;
            item.active = detector.active;
            detectorItems.push_back(item);
        }

        const QString preferredId = preferredCollisionDetectorId();
        m_updating = true;
        m_widget.setCollisionDetectors(detectorItems, preferredId);
        m_updating = false;

        const QString detectorId = m_widget.currentCollisionDetectorId();
        if(m_selectedCollisionDetectorId.isEmpty()) {
            m_selectedCollisionDetectorId = detectorId;
        }
        refreshCollisionResults(detectorId, true);
    }

    void MotionControlModuleController::refreshTrajectories()
    {
        QVector<MotionControlWidget::TrajectoryItem> items;
        for(const motion_planning::StoredMotionPlan& plan :
            motion_planning::MotionPlanningProjectStore::plans(m_context.document())) {
            if(!m_selectedRobotId.isEmpty() && plan.robotId != m_selectedRobotId.toStdString()) {
                continue;
            }
            MotionControlWidget::TrajectoryItem item;
            item.id = QString::fromStdString(plan.id);
            item.label = QString::fromStdString(plan.name.empty() ? plan.id : plan.name);
            items.push_back(item);
        }
        m_widget.setTrajectories(items);
        updateTrajectoryStatus();
        if(m_workbenchActive) updateTrajectoryPreview();
    }

    void MotionControlModuleController::handleRobotStateUpdated()
    {
        if(!m_workbenchActive) {
            return;
        }
        if(m_autoMotionStates.value(m_selectedRobotId).enabled) {
            updateRowsFromScene();
        }
        refreshCollisionResults(m_widget.currentCollisionDetectorId());
    }

    void MotionControlModuleController::handleEvent(const RobotQtViewerEvent& event)
    {
        if(!m_workbenchActive) {
            return;
        }
        switch(event.kind) {
        case RobotQtViewerEventKind::SelectionChanged:
            break;
        case RobotQtViewerEventKind::RobotRuntimeChanged:
            updateRowsFromScene();
            refreshCollisionMonitor();
            break;
        case RobotQtViewerEventKind::ProjectDocumentChanged:
            cancelPreparation();
            refreshTrajectories();
            refreshCollisionMonitor();
            break;
        case RobotQtViewerEventKind::ViewportReloaded:
            clearCylinderVisuals();
            cancelPreparation();
            updateTcpTrace();
            updateTrajectoryPreview();
            refreshCollisionMonitor();
            break;
        case RobotQtViewerEventKind::CollisionChanged:
            refreshCollisionMonitor();
            break;
        default:
            break;
        }
    }

    void MotionControlModuleController::handleRobotSelectionChanged(const QString& robotId)
    {
        if(m_updating) {
            return;
        }
        selectRobot(robotId);
    }

    std::optional<motion_planning::StoredMotionPlan> MotionControlModuleController::selectedPlan(const QString& id) const
    {
        for(auto& plan : motion_planning::MotionPlanningProjectStore::plans(m_context.document())) {
            if(plan.id == id.toStdString() && plan.robotId == m_selectedRobotId.toStdString()) {
                return std::move(plan);
            }
        }
        return std::nullopt;
    }

    void MotionControlModuleController::updateTrajectoryPreview()
    {
        auto* view = m_context.motionPlanningViewport();
        if(!view) return;
        const QString overlayId = QStringLiteral("robotRunReferencePath");
        if(!m_workbenchActive || !m_showReferencePath) {
            view->clearTrajectoryControlPointOverlay(overlayId);
            return;
        }
        const auto plan = selectedPlan(m_widget.currentTrajectoryId());
        if(!plan || plan->cartesianControlPoints.empty()) {
            view->clearTrajectoryControlPointOverlay(overlayId);
            return;
        }
        std::vector<simulation_project::TransformDesc> points;
        points.reserve(plan->cartesianControlPoints.points.size());
        for(const auto& point : plan->cartesianControlPoints.points) points.push_back(coordinatePose(point.tcpPose));
        view->setTrajectoryControlPointOverlay(overlayId, points, true, false);
        view->setTrajectoryControlPointLineVisible(true);
    }

    void MotionControlModuleController::updateTcpTrace()
    {
        if(auto* view = m_context.motionPlanningViewport()) {
            view->setEndEffectorTraceVisible(m_selectedRobotId, m_workbenchActive && m_tcpTraceVisible);
        }
    }

    void MotionControlModuleController::tickTrajectory()
    {
        if(!m_workbenchActive ||
            m_runService.trajectorySnapshot().state != robotruntime::RobotRunExecutionState::Running) {
            m_playbackTimer.stop();
            return;
        }
        const double elapsed = 1e-9 * static_cast<double>(m_playbackClock.nsecsElapsed());
        m_playbackClock.restart();
        const auto result = m_runService.stepTrajectory(elapsed * m_widget.trajectoryPlaybackRate());
        if(!result.success) {
            m_playbackTimer.stop();
            m_runService.pauseTrajectory();
            m_widget.setTrajectoryStatus(QString::fromStdString(result.message));
            return;
        }
        if(auto* view = m_context.motionPlanningViewport(); view && m_tcpTraceVisible) {
            view->appendEndEffectorTraceSample();
        }
        updateRowsFromScene();
        updateTrajectoryStatus();
        m_context.documentController().publishRobotRuntimeChanged(QStringLiteral("robotRunPlayback"));
    }

    void MotionControlModuleController::loadTrajectory(const QString& trajectoryId)
    {
        if(trajectoryId.isEmpty()) {
            return;
        }
        const auto planIt = selectedPlan(trajectoryId);
        if(!planIt) {
            emit statusMessageRequested(QStringLiteral("Motion plan was not found."), 4000);
            return;
        }
        cancelPreparation();
        if(m_playbackTimer.isActive()) {
            m_playbackTimer.stop();
            m_runService.pauseTrajectory();
        }
        if(planIt->trajectory.empty()) {
            prepareCartesianTrajectory(*planIt);
        } else {
            loadJointTrajectory(*planIt);
        }
    }

    void MotionControlModuleController::cancelPreparation()
    {
        if(m_preparation) {
            m_preparation->store(true);
            m_preparation.reset();
        }
    }

    void MotionControlModuleController::prepareCartesianTrajectory(motion_planning::StoredMotionPlan plan)
    {
        const QStringList names = movableJoints(m_selectedRobotId);
        const QStringList types = m_robotMovableJointTypes.value(m_selectedRobotId);
        if(names.size() > 6) {
            prepareCoordinatedTrajectory(std::move(plan));
            return;
        }
        auto* view = m_context.motionPlanningViewport();
        if(!view || names.size() != 6 || names.size() != types.size() ||
            !std::all_of(types.begin(), types.end(), isRevoluteJointType) ||
            plan.cartesianControlPoints.empty()) {
            m_widget.setTrajectoryStatus(tr("Cartesian preparation requires a six-axis revolute robot and TCP poses."));
            return;
        }

        motion_planning::CartesianIkOptions options;
        options.robotId = plan.robotId;
        for(const auto& name : names) {
            const std::string jointName = name.toStdString();
            double seed = 0;
            if(!m_runService.jointValue(plan.robotId, jointName, seed)) {
                m_widget.setTrajectoryStatus(tr("The robot's current joint configuration is unavailable."));
                return;
            }
            options.jointNames.push_back(jointName);
            options.seedJoints.push_back(seed);
        }
        auto fk = view->robotForwardKinematics(m_selectedRobotId, options.jointNames, true);
        const auto projectPath = m_context.projectSession().path();
        const auto basePath = projectPath.empty() ? simulation_project::RuntimePaths::applicationRoot() : projectPath.parent_path();
        std::string error;
        const auto& document = m_context.document();
        if(!fk || !motion_planning::ProjectTrajectoryInverseKinematics::readRevoluteJointLimits(
                document, basePath, plan.robotId, options.jointNames, options.lower, options.upper, error)) {
            m_widget.setTrajectoryStatus(error.empty() ? tr("TCP kinematics are unavailable.") : QString::fromStdString(error));
            return;
        }

        const int frameRate = m_widget.trajectoryFrameRate();
        const bool blendCnt = m_widget.blendFanucCorners();
        beginPreparation([document, plan = std::move(plan), options = std::move(options), fk = std::move(fk),
            frameRate, blendCnt](const auto& cancelled) mutable {
            options.worldForwardKinematics = [cancelled, fk](const std::vector<double>& q) {
                if(cancelled->load()) throw std::runtime_error("Trajectory preparation cancelled.");
                return fk(q);
            };
            plan.cartesianControlPoints = motion_planning::sampleFanucProgram(plan, frameRate, blendCnt,
                [cancelled] { return cancelled->load(); });
            return motion_planning::ProjectTrajectoryInverseKinematics::solveCartesianControlPoints(document, plan, options);
        });
    }

    void MotionControlModuleController::beginPreparation(
        std::function<motion_planning::CartesianIkResult(const std::shared_ptr<std::atomic_bool>&)> solve,
        bool storeResult, std::function<void(const motion_planning::StoredMotionPlan&)> apply)
    {
        cancelPreparation();
        const auto cancelled = std::make_shared<std::atomic_bool>(false);
        m_preparation = cancelled;
        using Result = motion_planning::CartesianIkResult;
        auto task = std::make_shared<std::packaged_task<Result()>>(
            [solve = std::move(solve), cancelled] { return solve(cancelled); });
        auto future = std::make_shared<std::future<Result>>(task->get_future());
        QThreadPool::globalInstance()->start(QRunnable::create([task] { (*task)(); }));
        auto* watcher = new QTimer(this);
        connect(watcher, &QTimer::timeout, this, [this, watcher, future, cancelled, storeResult, apply = std::move(apply)] {
            if(cancelled->load()) {
                watcher->deleteLater();
                return;
            }
            if(future->wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
            watcher->deleteLater();
            m_preparation.reset();
            try {
                const auto result = future->get();
                if(!storeResult && !result.plan.id.empty() &&
                    result.plan.id != m_widget.currentTrajectoryId().toStdString()) return;
                if(result.success) {
                    if(apply && !storeResult) {
                        apply(result.plan);
                        return;
                    }
                    if(storeResult) {
                        const auto saved = m_context.documentController().mutateProject(
                            QStringLiteral("robotRunSavePreparedTrajectory"), ProjectDirtyPolicy::UserEdit,
                            [&result](simulation_project::ProjectDocumentService& service, bool& changed, std::string& error) {
                                changed = motion_planning::MotionPlanningProjectStore::upsertPlan(service.document(), result.plan, &error);
                                return changed;
                            });
                        if(!saved.success) {
                            m_widget.setTrajectoryStatus(saved.message);
                            return;
                        }
                        refreshTrajectories();
                        m_widget.selectTrajectory(QString::fromStdString(result.plan.id));
                    }
                    loadJointTrajectory(result.plan);
                    if(apply && !m_trajectoryNeedsReload) apply(result.plan);
                } else {
                    m_widget.setTrajectoryStatus(result.diagnostics.empty() ? tr("Cartesian preparation failed.") :
                        QString::fromStdString(result.diagnostics.front().message));
                }
            } catch(const std::exception& exception) {
                m_widget.setTrajectoryStatus(QString::fromUtf8(exception.what()));
            }
        });
        watcher->start(50);
        m_widget.setTrajectoryStatus(tr("Preparing Cartesian trajectory..."));
    }

    void MotionControlModuleController::loadJointTrajectory(const motion_planning::StoredMotionPlan& plan)
    {
        const robotruntime::RobotRunCommandResult result = m_runService.loadTrajectory(
            plan.robotId, plan.id, plan.jointNames, plan.trajectory);
        m_trajectoryNeedsReload = !result.success;
        if(auto* view = m_context.motionPlanningViewport(); result.success && view && m_tcpTraceVisible) {
            view->clearEndEffectorTrace();
        }
        m_widget.setTrajectoryStatus(QString::fromStdString(result.message));
        emit statusMessageRequested(QString::fromStdString(result.message), result.success ? 3000 : 5000);
    }

    void MotionControlModuleController::startTrajectory()
    {
        if(m_preparation) return;
        const auto snapshot = m_runService.trajectorySnapshot();
        if(m_trajectoryNeedsReload || snapshot.robotId != m_selectedRobotId.toStdString() ||
            snapshot.trajectoryId != m_widget.currentTrajectoryId().toStdString()) {
            m_widget.setTrajectoryStatus(tr("Load the selected trajectory before playback."));
            return;
        }
        stopAllAutoMotion();
        const robotruntime::RobotRunCommandResult result = m_runService.startTrajectory();
        if(result.success) {
            if(auto* view = m_context.motionPlanningViewport(); view && m_tcpTraceVisible) {
                view->appendEndEffectorTraceSample();
            }
            m_playbackClock.start();
            m_playbackTimer.start(1000 / m_widget.trajectoryFrameRate());
        }
        m_widget.setTrajectoryStatus(QString::fromStdString(result.message));
        emit statusMessageRequested(QString::fromStdString(result.message), result.success ? 3000 : 5000);
    }

    void MotionControlModuleController::pauseTrajectory()
    {
        const robotruntime::RobotRunCommandResult result = m_runService.pauseTrajectory();
        if(result.success) m_playbackTimer.stop();
        m_widget.setTrajectoryStatus(QString::fromStdString(result.message));
        emit statusMessageRequested(QString::fromStdString(result.message), result.success ? 3000 : 5000);
    }

    void MotionControlModuleController::stopTrajectory()
    {
        if(m_preparation) {
            cancelPreparation();
            m_widget.setTrajectoryStatus(tr("Trajectory preparation cancelled."));
            return;
        }
        m_playbackTimer.stop();
        const robotruntime::RobotRunCommandResult result = m_runService.stopTrajectory();
        m_widget.setTrajectoryStatus(QString::fromStdString(result.message));
        emit statusMessageRequested(QString::fromStdString(result.message), result.success ? 3000 : 5000);
        if(result.success) {
            updateRowsFromScene();
        }
    }

    void MotionControlModuleController::stepTrajectory()
    {
        if(m_playbackTimer.isActive() || m_preparation || m_trajectoryNeedsReload) return;
        const auto snapshot = m_runService.trajectorySnapshot();
        if(snapshot.robotId != m_selectedRobotId.toStdString() ||
            snapshot.trajectoryId != m_widget.currentTrajectoryId().toStdString()) return;
        const robotruntime::RobotRunCommandResult result = m_runService.stepTrajectory(0.1);
        m_widget.setTrajectoryStatus(QString::fromStdString(result.message));
        emit statusMessageRequested(QString::fromStdString(result.message), result.success ? 2000 : 5000);
        if(result.success) {
            updateRowsFromScene();
            m_context.documentController().publishRobotRuntimeChanged(QStringLiteral("trajectoryStep"));
        }
    }

    void MotionControlModuleController::updateTrajectoryStatus()
    {
        const robotruntime::RobotRunExecutionSnapshot snapshot = m_runService.trajectorySnapshot();
        if(snapshot.state == robotruntime::RobotRunExecutionState::Idle) {
            m_widget.setTrajectoryStatus(QStringLiteral("No trajectory loaded"));
            return;
        }
        m_widget.setTrajectoryStatus(
            QStringLiteral("%1: %2 / %3 s")
                .arg(QString::fromStdString(snapshot.trajectoryId))
                .arg(snapshot.time, 0, 'f', 2)
                .arg(snapshot.duration, 0, 'f', 2));
    }

    void MotionControlModuleController::handleJointDisplayValueChanged(
        const QString& jointName,
        const QString& jointType,
        double displayValue)
    {
        if(m_updating || m_selectedRobotId.isEmpty() || jointName.isEmpty()) {
            return;
        }

        if(m_playbackTimer.isActive()) pauseTrajectory();
        const bool revolute = isRevoluteJointType(jointType);
        const double internalValue = revolute ? toRadians(displayValue) : displayValue;

        if(m_widget.autoMotionChecked()) {
            m_widget.setAutoMotionChecked(false);
            AutoMotionState state = m_autoMotionStates.value(m_selectedRobotId);
            state.enabled = false;
            m_autoMotionStates[m_selectedRobotId] = state;
            m_runService.setAutoMotion(
                m_selectedRobotId.toStdString(), false, 0.0, 0.0);
        }

        const robotruntime::RobotRunCommandResult result = m_runService.setJointValue(
            m_selectedRobotId.toStdString(),
            jointName.toStdString(),
            internalValue);
        if(!result.success) {
            emit statusMessageRequested(QString::fromStdString(result.message), 5000);
        }
    }

    void MotionControlModuleController::handleAutoMotionChanged()
    {
        if(m_updating || m_selectedRobotId.isEmpty()) {
            return;
        }

        const bool enabled = m_widget.autoMotionChecked();
        double amplitude = m_widget.autoAmplitude();
        const double speed = m_widget.autoSpeed();
        const AutoMotionState previousState = m_autoMotionStates.value(m_selectedRobotId);

        if(m_widget.hasRevoluteJoint()) {
            amplitude = toRadians(amplitude);
        }

        const robotruntime::RobotRunCommandResult result = m_runService.setAutoMotion(
            m_selectedRobotId.toStdString(), enabled, amplitude, speed);
        if(!result.success) {
            m_widget.setAutoMotionControls(
                previousState.enabled,
                previousState.amplitude,
                previousState.speed);
            emit statusMessageRequested(QString::fromStdString(result.message), 5000);
            return;
        }

        AutoMotionState state;
        state.enabled = enabled;
        state.amplitude = m_widget.autoAmplitude();
        state.speed = speed;
        m_autoMotionStates[m_selectedRobotId] = state;
    }

    void MotionControlModuleController::applyCurrentPoseAsInitial()
    {
        if(m_selectedRobotId.isEmpty()) {
            return;
        }

        const auto robotIt = std::find_if(
            m_context.document().robots.begin(),
            m_context.document().robots.end(),
            [&](const simulation_project::RobotDesc& robot) {
                return robot.id == m_selectedRobotId.toStdString();
            });
        if(robotIt == m_context.document().robots.end()) {
            emit statusMessageRequested("Selected robot is not in project.", 3000);
            return;
        }

        const QStringList movableJoints = m_robotMovableJoints.value(m_selectedRobotId);
        std::vector<simulation_project::JointValueDesc> updatedInitialJoints = robotIt->initialJoints;
        updatedInitialJoints.erase(
            std::remove_if(
                updatedInitialJoints.begin(),
                updatedInitialJoints.end(),
                [&](const simulation_project::JointValueDesc& joint) {
                    return movableJoints.contains(QString::fromStdString(joint.jointName));
                }),
            updatedInitialJoints.end());
        for(const QString& jointName : movableJoints) {
            bool ok = false;
            double value = 0.0;
            ok = m_runService.jointValue(
                m_selectedRobotId.toStdString(),
                jointName.toStdString(),
                value);
            if(ok) {
                updatedInitialJoints.push_back(makeJointValue(jointName, value));
            }
        }

        const std::string robotId = m_selectedRobotId.toStdString();
        const ProjectMutationResult mutationResult = m_context.documentController().mutateProject(
            QStringLiteral("motionInitialPose"),
            ProjectDirtyPolicy::UserEdit,
            [&](simulation_project::ProjectDocumentService& service, bool& changed, std::string& error) {
                simulation_project::ProjectDocument& document = service.document();
                auto mutableRobotIt = std::find_if(
                    document.robots.begin(),
                    document.robots.end(),
                    [&](const simulation_project::RobotDesc& robot) {
                        return robot.id == robotId;
                    });
                if(mutableRobotIt == document.robots.end()) {
                    error = "Selected robot is not in project.";
                    return false;
                }
                if(sameJointValues(mutableRobotIt->initialJoints, updatedInitialJoints)) {
                    changed = false;
                    return true;
                }
                mutableRobotIt->initialJoints = updatedInitialJoints;
                changed = true;
                return true;
            });
        if(!mutationResult.success) {
            emit statusMessageRequested(mutationResult.message, 5000);
            return;
        }
        emit statusMessageRequested(QString("Applied current pose to %1").arg(m_selectedRobotId), 3000);
    }

    void MotionControlModuleController::handleCollisionDetectorSelectionChanged(const QString& detectorId)
    {
        if(m_updating || detectorId.isEmpty()) {
            return;
        }

        m_selectedCollisionDetectorId = detectorId;
        IRobotQtViewerCollisionViewportPort* viewportServices = m_context.collisionViewport();
        if(viewportServices != nullptr) {
            viewportServices->setActiveCollisionDetector(detectorId);
            if(m_widget.collisionMonitoringChecked()) {
                viewportServices->setCollisionDetectorEnabled(detectorId, true);
                viewportServices->setCollisionQueriesEnabled(true);
                emit collisionQueriesEnabledChanged(true);
            }
        }
        refreshCollisionMonitor();
    }

    void MotionControlModuleController::handleCollisionMonitoringChanged(bool enabled)
    {
        const QString detectorId = m_widget.currentCollisionDetectorId();
        if(detectorId.isEmpty()) {
            return;
        }

        m_selectedCollisionDetectorId = detectorId;
        IRobotQtViewerCollisionViewportPort* viewportServices = m_context.collisionViewport();
        if(viewportServices == nullptr) {
            return;
        }

        viewportServices->setActiveCollisionDetector(detectorId);
        viewportServices->setCollisionDetectorEnabled(detectorId, enabled);
        viewportServices->setCollisionQueriesEnabled(enabled);
        if(!enabled) {
            viewportServices->setCollisionGeometryVisible(false);
            m_widget.setCollisionGeometryChecked(false);
            emit collisionGeometryVisibleChanged(false);
        }
        emit collisionQueriesEnabledChanged(enabled);
        refreshCollisionMonitor();
    }

    void MotionControlModuleController::handleCollisionGeometryVisibilityChanged(bool visible)
    {
        IRobotQtViewerCollisionViewportPort* viewportServices = m_context.collisionViewport();
        if(viewportServices == nullptr) {
            return;
        }

        if(visible && !m_widget.collisionMonitoringChecked()) {
            m_widget.setCollisionGeometryChecked(false);
            emit statusMessageRequested(QStringLiteral("Enable collision detection before showing collision models."), 3000);
            return;
        }

        viewportServices->setCollisionGeometryVisible(visible);
        emit collisionGeometryVisibleChanged(visible);
    }

    void MotionControlModuleController::refreshRobotSelection()
    {
        QVector<MotionControlWidget::RobotItem> items;
        QStringList appendedIds;

        for(const simulation_project::RobotDesc& robot : m_context.document().robots) {
            const QString robotId = QString::fromStdString(robot.id);
            if(robotId.isEmpty() || !m_robotMovableJoints.contains(robotId)) {
                continue;
            }

            MotionControlWidget::RobotItem item;
            item.id = robotId;
            const QString robotName = QString::fromStdString(robot.name);
            item.label = robotName.isEmpty() || robotName == robotId
                ? robotId
                : QStringLiteral("%1 (%2)").arg(robotName, robotId);
            items.push_back(item);
            appendedIds.push_back(robotId);
        }

        QStringList remainingIds = m_robotMovableJoints.keys();
        remainingIds.erase(
            std::remove_if(
                remainingIds.begin(),
                remainingIds.end(),
                [&](const QString& robotId) {
                    return appendedIds.contains(robotId);
                }),
            remainingIds.end());
        std::sort(remainingIds.begin(), remainingIds.end());

        for(const QString& robotId : remainingIds) {
            MotionControlWidget::RobotItem item;
            item.id = robotId;
            item.label = robotId;
            items.push_back(item);
        }

        m_widget.setRobots(items, m_selectedRobotId);
    }

    QString MotionControlModuleController::firstAvailableRobotId() const
    {
        for(const simulation_project::RobotDesc& robot : m_context.document().robots) {
            const QString robotId = QString::fromStdString(robot.id);
            if(m_robotMovableJoints.contains(robotId)) {
                return robotId;
            }
        }

        QStringList ids = m_robotMovableJoints.keys();
        std::sort(ids.begin(), ids.end());
        return ids.isEmpty() ? QString() : ids.front();
    }

    void MotionControlModuleController::refreshCollisionResults(
        const QString& detectorId,
        bool force)
    {
        if(!m_workbenchActive) {
            return;
        }

        CollisionResultsWidget* resultsWidget = m_widget.collisionResultsWidget();
        const bool updateDetails =
            m_collisionDetailsWidget != nullptr && m_collisionDetailsWidget->isVisible();
        if(resultsWidget == nullptr && !updateDetails) {
            return;
        }
        if(!force && m_collisionResultsRefreshTimer.isValid() &&
            m_collisionResultsRefreshTimer.elapsed() < kCollisionResultsRefreshIntervalMs) {
            return;
        }
        m_collisionResultsRefreshTimer.restart();

        std::vector<CollisionRuntimeDetectorInfo> runtimeDetectors;
        if(m_context.collisionViewport() != nullptr) {
            runtimeDetectors = m_context.collisionViewport()->collisionRuntimeDetectors();
        }

        CollisionResultDocumentFacade facade(m_context.document());
        const CollisionResultsViewModel viewModel = facade.buildViewModel(
            detectorId,
            m_context.collisionViewport() != nullptr,
            runtimeDetectors,
            QString(),
            QString());
        if(resultsWidget != nullptr) {
            resultsWidget->setResults(viewModel);
        }
        if(updateDetails) {
            m_collisionDetailsWidget->setResults(viewModel);
        }
    }

    QString MotionControlModuleController::preferredCollisionDetectorId() const
    {
        if(!m_selectedCollisionDetectorId.isEmpty()) {
            return m_selectedCollisionDetectorId;
        }
        return m_widget.currentCollisionDetectorId();
    }
}
