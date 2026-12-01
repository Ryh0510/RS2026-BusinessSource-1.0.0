#include <NativePlanning/ProjectMotionPlanning/ProjectTrajectoryRecord.h>
#include "NativeRunModuleController.h"
#include <NativePlanning/ProjectMotionPlanning/ProjectCollisionMonitorOptions.h>
#include "FreeformWorkpiecePlacement.h"
#include "UserCoordinateFrame.h"

#include "CollisionResultDocumentFacade.h"
#include "CollisionResultsWidget.h"
#include "NativeRunWidget.h"
#include <NativePlanning/ProjectMotionPlanning/ProgramDemoTrajectory.h>
#include <QJsonObject>
#include <iostream>
#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerDocumentController.h"
#include "RobotQtViewerViewportPorts.h"

#include <SimulationProject/ProjectDocument.h>
#include <SimulationProject/AssetResolver.h>
#include <RobotIO/IRobotLoader.h>
#include <SimulationProject/ProjectDocumentService.h>
#include <RobotRuntime/RobotRunService.h>
#include <NativePlanning/MotionPlanningCore/MotionPlanning.h>

#include <NativePlanning/ProjectMotionPlanning/TrajectoryInverseKinematics.h>
#include <NativePlanning/ProjectMotionPlanning/TrajectoryOptimization.h>
#include <QTimer>
#include <QProcess>
#include <QFileDialog>
#include <QInputDialog>
#include <QScopedValueRollback>
#include <QFileInfo>
#include <QCoreApplication>
#include <QDir>
#include <QJsonDocument>
#include <QJsonArray>
#include <QUuid>
#include <QStandardPaths>
#include <atomic>
#include <mutex>
#include <thread>
#include <cmath>
#include <stdexcept>
#include <algorithm>
#include <cstddef>
#include <vector>

namespace
{
    constexpr double kPi = 3.14159265358979323846;
    constexpr qint64 kCollisionResultsRefreshIntervalMs = 100;

    rws_native_program::ProgramDemoTiming fanucDemoTiming(const QString& mode)
    {
        return mode == QStringLiteral("CNTv2") ? rws_native_program::ProgramDemoTiming::FanucCntV2
            : rws_native_program::ProgramDemoTiming::Fanuc8ms;
    }

    const char* fanucDemoVersion(const QString& mode)
    {
        using rws_native_program::ProgramDemoTiming;
        using rws_native_program::ProgramDemoTrajectory;
        return fanucDemoTiming(mode) == ProgramDemoTiming::FanucCntV2
            ? ProgramDemoTrajectory::fanucCntV2TimingVersion() : ProgramDemoTrajectory::fanucTimingVersion();
    }

    QJsonArray localCornerReport(const rws_native_program::ProgramDemoCalibration& report)
    {
        QJsonArray result;
        for(const auto& corner:report.localCorners)result.append(QJsonObject{
            {"move_index",double(corner.move)},{"reference_scale_mm",corner.referenceScale*1000},
            {"turn",corner.turn},{"requested_trim_mm",corner.requestedTrim*1000},
            {"segment_limit_mm",corner.segmentLimit*1000},{"actual_trim_mm",corner.actualTrim*1000},
            {"length_limited",corner.lengthLimited}});
        return result;
    }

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
    using namespace rws_native_program;
    struct NativeRunModuleController::Preparation {
        std::atomic<bool> cancelled{false}, done{false};
        std::atomic<std::size_t> completed{0}, total{0};
        std::atomic<int> stage{0};
        ProgramDemoResult result;
        robottrajectory::JointTrajectory trajectory;
        QString error;
        QString interpolation;
        int frameRate = ProgramDemoTrajectory::defaultFrameRate;
    };

    NativeRunModuleController::~NativeRunModuleController() {
        // The scroll area's widget can already be destroyed; do not touch m_widget here.
        if(m_preparation) m_preparation->cancelled = true;
        cancelCoordinatedPreparation();
        if(m_playbackTimer) m_playbackTimer->stop();
        if(m_importProcess) { m_importProcess->disconnect(this); m_importProcess->kill(); }
    }

    NativeRunModuleController::NativeRunModuleController(
        NativeRunWidget& widget,
        RobotQtViewerDocumentContext& context,
        robotruntime::IRobotRunService& runService,
        QObject* parent)
        : QObject(parent)
        , m_widget(widget)
        , m_context(context)
        , m_runService(runService)
    {
        m_playbackTimer = new QTimer(this);
        m_playbackTimer->setTimerType(Qt::PreciseTimer);
        m_playbackTimer->setInterval(16);
        connect(m_playbackTimer, &QTimer::timeout, this, &NativeRunModuleController::playbackTick);
        connect(&m_widget, &NativeRunWidget::trajectoryFileRequested, this, &NativeRunModuleController::importTrajectoryFile);
        connect(&m_widget, &NativeRunWidget::trajectoryExportRequested, this, &NativeRunModuleController::exportCurrentTrajectory);
        connect(&m_widget, &NativeRunWidget::placementSearchRequested, this, &NativeRunModuleController::findOptimalPlacement);
        connect(&m_widget,&NativeRunWidget::trajectoryOptimizationRequested,this,&NativeRunModuleController::optimizeCurrentTrajectory);
        connect(&m_widget, &NativeRunWidget::trajectorySelectionChanged, this, [this]() {
            if(m_selectingTrajectory || m_updating || !m_workbenchActive)return;
            invalidatePlayback();previewSelectedTrajectory(m_previewId!=m_widget.currentTrajectoryId());
        });
        connect(&m_widget,&NativeRunWidget::trajectoryInterpolationChanged,this,[this]() {
            invalidatePlayback();
            if(m_workbenchActive && !m_widget.currentTrajectoryId().isEmpty())previewSelectedTrajectory(false,false);
        });
        connect(&m_widget, &NativeRunWidget::jointDisplayValueChanged,
            this, &NativeRunModuleController::handleJointDisplayValueChanged);
        connect(&m_widget, &NativeRunWidget::robotSelectionChanged,
            this, &NativeRunModuleController::handleRobotSelectionChanged);
        connect(&m_widget, &NativeRunWidget::autoMotionChanged,
            this, &NativeRunModuleController::handleAutoMotionChanged);
        connect(&m_widget,&NativeRunWidget::motionTemplateChanged,this,[this]() {
            stopAllAutoMotion();invalidatePlayback();refreshTrajectories();
            if(m_widget.autoMotionMode()==1) {
                m_selectingTrajectory=true;m_widget.selectTrajectory("builtin:cylinder-raster");m_selectingTrajectory=false;
                m_widget.setTrajectoryStatus(QStringLiteral("圆柱联合模板：设置尺寸后点击“生成并准备圆柱栅格”。"));
            }
        });
        connect(&m_widget,&NativeRunWidget::cylinderTemplateRequested,this,&NativeRunModuleController::prepareCylinderTemplate);
        connect(&m_widget,&NativeRunWidget::coordinatedExampleRequested,this,&NativeRunModuleController::addCoordinatedExample);
        connect(&m_widget, &NativeRunWidget::applyInitialPoseRequested,
            this, &NativeRunModuleController::applyCurrentPoseAsInitial);
        connect(&m_widget, &NativeRunWidget::collisionDetectorSelectionChanged,
            this, &NativeRunModuleController::handleCollisionDetectorSelectionChanged);
        connect(&m_widget, &NativeRunWidget::collisionMonitoringChanged,
            this, &NativeRunModuleController::handleCollisionMonitoringChanged);
        connect(&m_widget, &NativeRunWidget::collisionGeometryVisibilityChanged,
            this, &NativeRunModuleController::handleCollisionGeometryVisibilityChanged);
        connect(&m_widget, &NativeRunWidget::virtualBafflesVisibilityChanged, this, [this](bool visible) {
            if(auto* viewport=m_context.collisionViewport()) viewport->setVirtualBafflesVisible(visible);
        });
        connect(&m_widget, &NativeRunWidget::trajectoryLoadRequested,
            this, &NativeRunModuleController::loadTrajectory);
        connect(&m_widget, &NativeRunWidget::trajectoryPlaybackRateChanged,this,[this](double rate) {
            if(m_demoRunning) {
                m_demoTime+=m_demoClock.nsecsElapsed()/1e9*m_playbackRate;
                m_demoClock.restart();
            }
            m_playbackRate=rate;
        });
        connect(&m_widget, &NativeRunWidget::trajectoryStartRequested,
            this, &NativeRunModuleController::startTrajectory);
        connect(&m_widget, &NativeRunWidget::trajectoryPauseRequested,
            this, &NativeRunModuleController::pauseTrajectory);
        connect(&m_widget, &NativeRunWidget::trajectoryStopRequested,
            this, &NativeRunModuleController::stopTrajectory);
        connect(&m_widget, &NativeRunWidget::trajectoryStepRequested,
            this, &NativeRunModuleController::stepTrajectory);
        connect(&m_widget,&NativeRunWidget::tcpTraceVisibilityChanged,this,[this](bool visible) {
            if(auto* viewport=m_context.motionPlanningViewport()) {
                viewport->setEndEffectorTraceVisible(m_selectedRobotId,visible);
                m_traceTime=m_widget.property("trajectoryPlaybackTime").toDouble();
                m_traceRevision=-1;
            }
        });
        connect(&m_widget, &NativeRunWidget::tcpKinematicsVisibilityChanged,
            this, &NativeRunModuleController::syncTrajectoryKinematicsVisibility);
        auto* traceSync=new QTimer(this);
        traceSync->setInterval(200);
        connect(traceSync,&QTimer::timeout,this,[this]() {
            if(auto* viewport=m_context.motionPlanningViewport()) {
                const auto state=viewport->endEffectorTraceState();
                if(state.contains("enabled")) m_widget.setTcpTraceChecked(state.value("enabled").toBool());
            }
        });
        traceSync->start();
    }

    bool NativeRunModuleController::isUpdating() const
    {
        return m_updating;
    }

    QStringList NativeRunModuleController::movableJoints(const QString& robotId) const
    {
        return m_robotMovableJoints.value(robotId);
    }

    void NativeRunModuleController::setAutoMotionChecked(bool checked)
    {
        if(!m_selectedRobotId.isEmpty()) {
            AutoMotionState state = m_autoMotionStates.value(m_selectedRobotId);
            state.enabled = checked;
            m_autoMotionStates[m_selectedRobotId] = state;
        }
        m_widget.setAutoMotionChecked(checked);
    }

    void NativeRunModuleController::setRobotRuntime(
        const QString& robotId,
        const QStringList& movableJoints,
        const QStringList& movableJointTypes)
    {
        m_robotMovableJoints[robotId] = movableJoints;
        m_robotMovableJointTypes[robotId] = movableJointTypes;
        auto& limits = m_robotJointDisplayLimits[robotId];
        limits.clear();
        // Read metadata once when the runtime is installed, never on the UI update timer.
        const auto& document = m_context.document();
        const auto description = std::find_if(document.robots.begin(), document.robots.end(),
            [&](const auto& robot) { return robot.id == robotId.toStdString(); });
        if(description != document.robots.end() && description->sourceType == "urdf") {
            try {
                const auto projectPath = m_context.projectSession().path();
                const auto basePath = projectPath.empty()
                    ? std::filesystem::current_path() : projectPath.parent_path();
                const auto assetContext = simulation_project::AssetResolver::makeProjectContext(basePath, document);
                const auto path = simulation_project::AssetResolver::resolveProjectPath(assetContext, description->sourcePath);
                const auto models = IRobotLoader::get_robots(RobotType::URDFRobot, path.u8string());
                if(description->sourceModelIndex >= 0 &&
                   static_cast<std::size_t>(description->sourceModelIndex) < models.size()) {
                    for(const auto& joint : models[description->sourceModelIndex].joints) {
                        const auto name = QString::fromStdString(joint.name);
                        if(!movableJoints.contains(name) || joint.continuous || !joint.hasPositionLimits ||
                           !std::isfinite(joint.lowerPositionLimit) || !std::isfinite(joint.upperPositionLimit) ||
                           joint.lowerPositionLimit > joint.upperPositionLimit) {
                            continue;
                        }
                        const bool angular = joint.type == robot::JointType::Revolute;
                        limits.insert(name, qMakePair(
                            angular ? toDegrees(joint.lowerPositionLimit) : joint.lowerPositionLimit,
                            angular ? toDegrees(joint.upperPositionLimit) : joint.upperPositionLimit));
                    }
                }
            } catch(const std::exception& error) {
                qWarning("Unable to read manual joint limits for %s: %s", qPrintable(robotId), error.what());
            }
        }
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

    void NativeRunModuleController::setCollisionDetailsWidget(CollisionResultsWidget* widget)
    {
        m_collisionDetailsWidget = widget;
        refreshCollisionResults(m_widget.currentCollisionDetectorId(), true);
    }

    void NativeRunModuleController::setWorkbenchActive(bool active)
    {
        if(m_workbenchActive == active) {
            return;
        }
        if(!active) {
            if(m_preparation || m_coordinatedPreparation || m_importProcess) invalidatePlayback();
            else if(m_demoRunning) pauseTrajectory();
        }
        m_workbenchActive = active;
        if(auto* viewport = m_context.motionPlanningViewport()) viewport->setNativePlanningPresentation(active);
        syncTrajectoryKinematicsVisibility();
        if(auto* viewport = m_context.collisionViewport()) {
            viewport->setActiveCollisionDetectorOnly(active);
        }
        if(active)QTimer::singleShot(0,this,[this]() {
            if(!m_workbenchActive) return;
            const auto active = readRunTrajectoryRecord(m_context.document(), "rws.active_trajectory");
            const auto id = active.value("id").toString();
            if(!id.isEmpty() && !active.value("hidden").toBool() &&
                m_widget.currentTrajectoryId() == "rws.trajectory." + id && m_previewId != m_widget.currentTrajectoryId()) {
                previewSelectedTrajectory(false, false);
            }
        });
        m_collisionResultsRefreshTimer.invalidate();
    }

    bool NativeRunModuleController::isWorkbenchActive() const
    {
        return m_workbenchActive;
    }

    void NativeRunModuleController::syncTrajectoryKinematicsVisibility()
    {
        if(auto* viewport = m_context.motionPlanningViewport())
            viewport->setTrajectoryKinematicsVisibility(m_workbenchActive,
                m_widget.tcpSpeedVisible(), m_widget.tcpAccelerationVisible());
    }

    void NativeRunModuleController::clearRuntime()
    {
        invalidatePlayback();
        m_previewId.clear();
        stopAllAutoMotion();
        m_robotMovableJoints.clear();
        m_robotMovableJointTypes.clear();
        m_robotJointDisplayLimits.clear();
        m_autoMotionStates.clear();
        refreshRobotSelection();
        selectRobot(QString());
    }

    void NativeRunModuleController::stopAllAutoMotion()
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

    void NativeRunModuleController::selectRobot(const QString& robotId)
    {
        const auto previousRobot=m_selectedRobotId;
        if(robotId != m_selectedRobotId) invalidatePlayback();
        m_selectedRobotId = m_robotMovableJoints.contains(robotId) ? robotId : QString();
        if(!previousRobot.isEmpty() && previousRobot!=m_selectedRobotId) {
            if(auto* viewport=m_context.motionPlanningViewport()) {
                const auto state=viewport->endEffectorTraceState();
                if(state.value("enabled").toBool() && state.value("robot_id").toString()==previousRobot)
                    viewport->setEndEffectorTraceVisible(m_selectedRobotId,!m_selectedRobotId.isEmpty());
            }
        }
        m_updating = true;
        m_widget.setRobotId(m_selectedRobotId);
        m_widget.setJoints(
            m_robotMovableJoints.value(m_selectedRobotId),
            m_robotMovableJointTypes.value(m_selectedRobotId));
        const auto limits = m_robotJointDisplayLimits.value(m_selectedRobotId);
        for(auto it = limits.cbegin(); it != limits.cend(); ++it) {
            m_widget.setJointDisplayLimits(it.key(), it.value().first, it.value().second);
        }
        const AutoMotionState state = m_autoMotionStates.value(m_selectedRobotId);
        m_widget.setAutoMotionControls(state.enabled, state.amplitude, state.speed);
        m_updating = false;
        updateRowsFromScene();
        refreshTrajectories();
    }

    void NativeRunModuleController::updateRowsFromScene()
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
    }

    void NativeRunModuleController::refreshCollisionMonitor()
    {
        IRobotQtViewerCollisionViewportPort* viewportServices = m_context.collisionViewport();
        if(viewportServices != nullptr && m_workbenchActive) {
            viewportServices->setActiveCollisionDetectorOnly(true);
        }
        const std::vector<CollisionRuntimeDetectorInfo> runtimeDetectors =
            viewportServices != nullptr
                ? viewportServices->collisionRuntimeDetectors()
                : std::vector<CollisionRuntimeDetectorInfo>();
        const bool collisionQueriesEnabled =
            viewportServices != nullptr && viewportServices->collisionQueriesEnabled();
        m_widget.setVirtualBafflesChecked(viewportServices != nullptr && viewportServices->virtualBafflesVisible());

        QVector<NativeRunWidget::CollisionDetectorItem> detectorItems;
        detectorItems.reserve(static_cast<int>(runtimeDetectors.size()) + 2);
        for(const CollisionRuntimeDetectorInfo& detector : runtimeDetectors) {
            NativeRunWidget::CollisionDetectorItem item;
            item.id = QString::fromStdString(detector.id);
            item.label = QString::fromStdString(detector.name.empty() ? detector.id : detector.name);
            item.enabled = detector.enabled && collisionQueriesEnabled;
            item.active = detector.active;
            detectorItems.push_back(item);
        }
        const auto addPreset = [&](const char* id, const QString& label) {
            const QString presetId = QString::fromLatin1(id);
            const auto item = std::find_if(detectorItems.begin(), detectorItems.end(),
                [&](const auto& detector) { return detector.id == presetId; });
            if(item == detectorItems.end()) detectorItems.push_back({presetId, label, false, false});
            else item->label = label;
        };
        addPreset(robotEnvironmentDetectorId, tr("机器人 × 外部场景"));
        addPreset(toolWorkpieceDetectorId, tr("工具 × 工件"));

        const QString preferredId = preferredCollisionDetectorId();
        m_updating = true;
        m_widget.setCollisionDetectors(detectorItems, preferredId);
        m_updating = false;

        const QString detectorId = m_widget.currentCollisionDetectorId();
        if(m_selectedCollisionDetectorId.isEmpty()) {
            m_selectedCollisionDetectorId = detectorId;
        }
        if(viewportServices != nullptr && m_workbenchActive && !detectorId.isEmpty() &&
            std::any_of(detectorItems.cbegin(), detectorItems.cend(), [&](const auto& item) {
                return item.id == detectorId && !item.active;
            })) {
            viewportServices->setActiveCollisionDetector(detectorId);
        }
        refreshCollisionResults(detectorId, true);
    }

    void NativeRunModuleController::refreshTrajectories()
    {
        QVector<NativeRunWidget::TrajectoryItem> items;
        if(m_widget.autoMotionMode()==1) items.push_back({QStringLiteral("builtin:cylinder-raster"),QStringLiteral("圆柱侧面上下栅格（联合模板）")});
        for(const rws_native_planning::StoredMotionPlan& plan :
            rws_native_planning::MotionPlanningProjectStore::plans(m_context.document())) {
            if(!m_selectedRobotId.isEmpty() && plan.robotId != m_selectedRobotId.toStdString()) {
                continue;
            }
            NativeRunWidget::TrajectoryItem item;
            item.id = QString::fromStdString(plan.id);
            item.label = QString::fromStdString(plan.name.empty() ? plan.id : plan.name);
            items.push_back(item);
        }
        for(const auto& [id, record] : listRunTrajectoryRecords(m_context.document())) {
            if(record.value("preview_only").toBool())continue;
            const auto robot = record.value("robot_id").toString();
            if(!robot.isEmpty() && robot != m_selectedRobotId) continue;
            NativeRunWidget::TrajectoryItem item;
            item.id = id;
            item.label = record.value("display_name").toString(record.value("name").toString());
            const auto cnt = record.value("ls_export_cnt").toObject();
            item.middleCnt = cnt.value("middle").toInt(-1);
            item.transitionCnt = cnt.value("transition").toInt(-1);
            if(item.label.isEmpty()) item.label = QFileInfo(record.value("source_file").toString()).fileName();
            if(item.label.isEmpty()) item.label = record.value("library_id").toString();
            item.label += QStringLiteral(" [%1 点]").arg(record.value("points").toArray().size());
            items.push_back(item);
        }
        m_widget.setTrajectories(items);
        m_widget.setTrajectoryPlaybackState(bool(m_preparation || m_coordinatedPreparation), m_demoRunning, m_demoPaused, !m_demo.empty());
    }

    void NativeRunModuleController::handleRobotStateUpdated()
    {
        if(!m_workbenchActive) {
            return;
        }
        if(m_autoMotionStates.value(m_selectedRobotId).enabled) {
            updateRowsFromScene();
        }
        if(m_coordinatedVisuals && !m_coordinatedPreparation && !m_coordinatedVisualUpdatePending) {
            // This notification can run synchronously inside RobotViewport::paintGL.
            // Mesh APIs make/done-current their own context; defer until paint ends.
            m_coordinatedVisualUpdatePending=true;
            const auto visuals=m_coordinatedVisuals;
            QTimer::singleShot(0,this,[this,visuals]() {
                m_coordinatedVisualUpdatePending=false;
                if(!m_workbenchActive || m_coordinatedVisuals!=visuals || m_coordinatedPreparation) return;
                std::vector<double> q;
                for(const auto& name:m_demoNames) {
                    double value=0;
                    if(!m_runService.jointValue(m_selectedRobotId.toStdString(),name,value)) return;
                    q.push_back(value);
                }
                updateCoordinatedVisuals(q);
            });
        }
        refreshCollisionResults(m_widget.currentCollisionDetectorId());
    }

    void NativeRunModuleController::handleEvent(const RobotQtViewerEvent& event)
    {
        // Invalidate even while another workbench is visible or playback is paused.
        if(event.kind == RobotQtViewerEventKind::ProjectDocumentChanged ||
           event.kind == RobotQtViewerEventKind::ViewportReloaded ||
           event.kind == RobotQtViewerEventKind::ViewportReloadRequested ||
           event.kind == RobotQtViewerEventKind::ProjectOpened ||
           event.kind == RobotQtViewerEventKind::ToolSetupChanged ||
           event.kind == RobotQtViewerEventKind::AttachmentChanged ||
           event.kind == RobotQtViewerEventKind::ViewportPreviewChanged) invalidatePlayback();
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
            refreshTrajectories();
            refreshCollisionMonitor();
            break;
        case RobotQtViewerEventKind::CollisionChanged:
        case RobotQtViewerEventKind::ViewportReloaded:
            refreshCollisionMonitor();
            break;
        default:
            break;
        }
    }

    void NativeRunModuleController::handleRobotSelectionChanged(const QString& robotId)
    {
        if(m_updating) {
            return;
        }
        selectRobot(robotId);
    }

    void NativeRunModuleController::invalidatePlayback()
    {
        cancelCoordinatedPreparation();
        clearCoordinatedVisuals();
        m_widget.setProperty("coordinatedMotionReport",QByteArray());
        if(m_preparation) m_preparation->cancelled = true;
        m_preparation.reset();
        if(m_importProcess) { m_importProcess->kill(); m_importProcess = nullptr; }
        m_demo.points.clear(); m_demoId.clear();
        if(auto* viewport = m_context.motionPlanningViewport())
            viewport->setPredictedTrajectoryKinematics({});
        m_previewId.clear();
        m_widget.setProperty("programDemoReport",QByteArray());
        m_demoRunning = m_demoPaused = false;
        m_demoTime = 0;
        if(m_playbackTimer) m_playbackTimer->stop();
        m_widget.setTrajectoryPlaybackState(false, false, false, false);
    }

    void NativeRunModuleController::importTrajectoryFile()
    {
        if(m_selectedRobotId.isEmpty()) { m_widget.setTrajectoryStatus(QStringLiteral("请先选择机器人")); return; }
        const auto filename = QFileDialog::getOpenFileName(&m_widget, QStringLiteral("加载轨迹（用户坐标系默认绑定转台）"), {},
            QStringLiteral("轨迹 (*.mod *.MOD *.ls *.LS *.txt *.TXT)"));
        if(filename.isEmpty()) return;
        invalidatePlayback();
        if(filename.endsWith(".oringe.txt",Qt::CaseInsensitive)) {
            try {
                QFile file(filename);if(!file.open(QIODevice::ReadOnly))throw std::runtime_error("无法读取候选轨迹");
                const auto imported=rws_native_planning::importTrajectoryCandidateArchive(file.readAll().toStdString());
                auto value=QJsonDocument::fromJson(QByteArray::fromStdString(imported)).object();
                const auto id=QStringLiteral("rws.trajectory.")+QUuid::createUuid().toString(QUuid::WithoutBraces);
                value["library_id"]=id.mid(15);value["robot_id"]=m_selectedRobotId;value["name"]=QFileInfo(filename).fileName();value["display_name"]=value["name"];
                const auto mutation=m_context.documentController().mutateProject(QStringLiteral("trajectoryCandidateImport"),ProjectDirtyPolicy::UserEdit,
                    [id,value](simulation_project::ProjectDocumentService& service,bool& changed,std::string&){appendRunTrajectoryRecord(service.document(), id.toStdString(), value);changed=true;return true;});
                if(!mutation.success)throw std::runtime_error(mutation.message.toStdString());
                refreshTrajectories();{QScopedValueRollback<bool> selecting(m_selectingTrajectory,true);m_widget.selectTrajectory(id);}
                m_widget.setTrajectoryStatus(QStringLiteral("候选轨迹已加载；点击一键优化将在当前场景重新验证。"));
            }catch(const std::exception& e){m_widget.setTrajectoryStatus(QString::fromUtf8(e.what()));}
            return;
        }
        // Use the same data-only parser as RWS import; never execute LS/MOD text.
        QString helper;
        QDir directory(QCoreApplication::applicationDirPath());
        for(int i = 0; i < 8; ++i) {
            const auto path = directory.filePath("Agent/runtime/legacy/native_import/native_trajectory_import.py");
            if(QFileInfo::exists(path)) { helper = path; break; }
            if(!directory.cdUp()) break;
        }
        QString python = qEnvironmentVariable("RWS_PYTHON");
        if(python.isEmpty()) python = QStandardPaths::findExecutable("python");
        if(python.isEmpty() && QFileInfo::exists("D:/anaconda3/python.exe")) python = "D:/anaconda3/python.exe";
        if(helper.isEmpty() || python.isEmpty()) { m_widget.setTrajectoryStatus(QStringLiteral("找不到 RWS 轨迹解析器或 Python，请配置 RWS_PYTHON")); return; }
        auto* process = new QProcess(this); m_importProcess = process;
        m_widget.setTrajectoryPlaybackState(true, false, false, false);
        m_widget.setTrajectoryStatus(QStringLiteral("正在解析轨迹…"));
        const auto robotId = m_selectedRobotId;
        connect(process, QOverload<int,QProcess::ExitStatus>::of(&QProcess::finished), this,
            [this, process, robotId](int code, QProcess::ExitStatus exit) {
                process->deleteLater();
                if(m_importProcess != process) return;
                m_importProcess = nullptr;
                const auto record = QJsonDocument::fromJson(process->readAllStandardOutput()).object();
                if(code || exit != QProcess::NormalExit || record.value("points").toArray().isEmpty()) {
                    m_widget.setTrajectoryStatus(QStringLiteral("加载失败：%1").arg(QString::fromUtf8(process->readAllStandardError()).left(1000)));
                    m_widget.setTrajectoryPlaybackState(false,false,false,false); return;
                }
                const auto id = QStringLiteral("rws.trajectory.") + QUuid::createUuid().toString(QUuid::WithoutBraces);
                auto value = record; value["library_id"] = id.mid(15); value["robot_id"] = robotId;
                const auto mutation = m_context.documentController().mutateProject(QStringLiteral("runTrajectoryImport"), ProjectDirtyPolicy::UserEdit,
                    [id,value](simulation_project::ProjectDocumentService& service, bool& changed, std::string&) {
                        appendRunTrajectoryRecord(service.document(), id.toStdString(), value); changed=true; return true;
                    });
                if(!mutation.success) { m_widget.setTrajectoryStatus(mutation.message); return; }
                refreshTrajectories();
                { QScopedValueRollback<bool> selecting(m_selectingTrajectory,true); m_widget.selectTrajectory(id); }
                previewSelectedTrajectory(true);

            });
        connect(process, &QProcess::errorOccurred, this, [this,process](QProcess::ProcessError) {
            if(m_importProcess != process) return;
            m_importProcess=nullptr;
            m_widget.setTrajectoryStatus(QStringLiteral("轨迹解析器启动失败：%1").arg(process->errorString()));
            m_widget.setTrajectoryPlaybackState(false,false,false,false); process->deleteLater();
        });
        process->start(python, {helper, filename});
    }

    bool NativeRunModuleController::previewSelectedTrajectory(bool promptDirection, bool persistSelection)
    {
        if(m_widget.currentTrajectoryId()==QStringLiteral("builtin:cylinder-raster")) {
            m_widget.setTrajectoryStatus(QStringLiteral("圆柱联合模板：点击“生成并准备圆柱栅格”。"));return true;
        }
        if(m_selectingTrajectory)return false;
        QScopedValueRollback<bool> selecting(m_selectingTrajectory,true);
        const auto id=m_widget.currentTrajectoryId();
        auto* viewport=m_context.motionPlanningViewport();
        if(!viewport || id.isEmpty())return false;
        QString error;
        try {
            QJsonObject record;
            record = readRunTrajectoryRecord(m_context.document(), id.toStdString());
            if(record.isEmpty()) {
                for(const auto& plan:rws_native_planning::MotionPlanningProjectStore::plans(m_context.document())) {
                    if(plan.id!=id.toStdString())continue;
                    auto points=plan.cartesianControlPoints.points;
                    if(points.empty()) {
                        const auto fk=viewport->robotForwardKinematics(QString::fromStdString(plan.robotId),plan.jointNames,true);
                        if(!fk)throw std::runtime_error("无法获取轨迹 TCP 正解");
                        bool mapSigns=false;
                        for(const auto& robot:m_context.document().robots)if(robot.id==plan.robotId)
                            mapSigns=robot.sourcePath.find("4600")!=std::string::npos || robot.id.find("4600")!=std::string::npos;
                        for(const auto& joint:plan.trajectory.points) {
                            robottrajectory::TimedCartesianPoint point;point.time=joint.time;
                            point.tcpPose=fk(mapSigns?rws_native_planning::ProjectTrajectoryInverseKinematics::irb4600RobotSystemJointValues(joint.q):joint.q);points.push_back(point);
                        }
                    }
                    QJsonArray entries;
                    for(std::size_t i=0;i<points.size();++i) {
                        const auto& pose=points[i].tcpPose;const Eigen::Quaterniond q(pose.linear());
                        double speed=50;
                        if(i>0 && points[i].time>points[i-1].time)speed=std::max(1.0,(pose.translation()-points[i-1].tcpPose.translation()).norm()*1000/(points[i].time-points[i-1].time));
                        entries.append(QJsonObject{{"position_m",QJsonArray{pose.translation().x(),pose.translation().y(),pose.translation().z()}},
                            {"quaternion_xyzw",QJsonArray{q.x(),q.y(),q.z(),q.w()}},
                            {"source",QJsonObject{{"motion",i==0?"J":"L"},{"speed",i==0?10:speed},{"speed_unit",i==0?"%":"mm/sec"},{"termination","FINE"}}}});
                    }
                    record=QJsonObject{{"library_id","run-plan-"+id},{"frame","world"},{"points",entries},{"preview_only",true}};break;
                }
            }
            if(record.isEmpty())throw std::runtime_error("轨迹已不存在");
            const auto saveSelection = [&](const QJsonObject& selected) {
                if(!persistSelection) return;
                const auto mutation = m_context.documentController().mutateProject(
                    "runTrajectorySelection", ProjectDirtyPolicy::UserEdit,
                    [selected](simulation_project::ProjectDocumentService& service, bool& changed, std::string&) {
                        const auto library = selected.value("library_id").toString();
                        upsertRunTrajectoryRecord(service.document(), "rws.trajectory." + library.toStdString(), selected);
                        upsertRunTrajectoryRecord(service.document(), "rws.active_trajectory", QJsonObject{{"id", library}});
                        changed = true;
                        return true;
                    });
                if(!mutation.success) throw std::runtime_error(mutation.message.toStdString());
                if(!m_context.assemblyViewport() || !m_context.assemblyViewport()->applyTrajectoryMetadataDocument(m_context.document()))
                    throw std::runtime_error("无法同步轨迹文档");
            };
            if(record.value("producer") == "freeform") {
                saveSelection(record);
                record["preserve_preview_visibility"] = !persistSelection;
                if(!viewport->showProgramTrajectory(record, error)) throw std::runtime_error(error.toStdString());
                m_previewId = id;
                m_widget.setTrajectoryStatus(QStringLiteral("已显示曲面轨迹及规划喷涂落点"));
                return true;
            }
            auto spray=record.value("spray").toObject();
            QString axis=spray.value("axis").toString("-z");
            if(promptDirection) {
                QInputDialog dialog(&m_widget);dialog.setObjectName("nativeRobotRunSprayDirectionDialog");
                dialog.setWindowTitle(QStringLiteral("选择喷涂方向"));
                dialog.setLabelText(QStringLiteral("沿每个 TCP 的局部 Z 轴与工件求交，绿色显示首次命中位置。"));
                dialog.setComboBoxItems({"+Z","-Z"});dialog.setComboBoxEditable(false);
                dialog.setTextValue(axis=="+z"?"+Z":"-Z");
                const auto reference=[&](const QString& choice) {
                    auto preview=record;auto direction=spray;
                    direction["axis"]=choice=="+Z"?"+z":"-z";
                    direction["distance_source"]="workpiece_first_hit";preview["spray"]=direction;
                    QString previewError;viewport->previewProgramTrajectoryDirection(preview,previewError);
                };
                QObject::connect(&dialog,&QInputDialog::textValueChanged,&dialog,reference);
                reference(dialog.textValue());
                const auto accepted=dialog.exec()==QDialog::Accepted;
                viewport->previewProgramTrajectoryDirection({},error);
                if(!accepted) {
                    if(!m_previewId.isEmpty())m_widget.selectTrajectory(m_previewId);
                    else viewport->showProgramTrajectory({},error);
                    m_widget.setTrajectoryStatus(QStringLiteral("已取消轨迹显示"));return false;
                }
                axis=dialog.textValue()=="+Z"?"+z":"-z";
            }
            spray["axis"]=axis;spray["distance_source"]="workpiece_first_hit";record["spray"]=spray;
            if(record.value("library_id").toString().isEmpty())record["library_id"]=id.mid(15);
            // Sample in the record's own frame: placement is applied once by the viewport.
            const auto moves=readProgramTrajectoryMoves(record,Eigen::Isometry3d::Identity());
            Eigen::Isometry3d worldFromRecord=Eigen::Isometry3d::Identity();
            if(record.value("frame").toString()=="user") {
                auto user=userCoordinateFrame(m_context.document());viewport->userCoordinateFrame(user);
                worldFromRecord=coordinateTransform(user);
                const auto workpiece=record.value("workpiece_id").toString();
                if(!workpiece.isEmpty()) {
                    const auto& objects=m_context.document().objects;
                    const auto found=std::find_if(objects.begin(),objects.end(),[&](const auto& o){return o.id==workpiece.toStdString();});
                    if(found==objects.end())throw std::runtime_error("Trajectory workpiece no longer exists");
                    worldFromRecord=coordinateTransform(found->transform);
                }
            }
            std::vector<std::string> previewNames;
            for(const auto& name:m_robotMovableJoints.value(m_selectedRobotId))previewNames.push_back(name.toStdString());
            const auto previewFk=viewport->robotForwardKinematics(m_selectedRobotId,previewNames,true);
            std::function<Eigen::Isometry3d(const std::vector<double>&)> localFk;
            if(previewFk) {
                const Eigen::Isometry3d recordFromWorld=worldFromRecord.inverse();
                localFk=[previewFk,recordFromWorld](const auto& q){return Eigen::Isometry3d(recordFromWorld*previewFk(q));};
            }
            ProgramDemoCalibration calibration;
            const auto interpolation=m_widget.trajectoryInterpolation()=="linear"?ProgramDemoInterpolation::Linear:ProgramDemoInterpolation::LocalBezierCnt;
            std::size_t corners=0;const auto samples=ProgramDemoTrajectory::sample(
                moves,m_widget.trajectoryFrameRate(),corners,{},&calibration,localFk,interpolation,
                fanucDemoTiming(m_widget.trajectoryInterpolation()));
            auto preview=record;QJsonArray points;
            const auto controls=record.value("points").toArray();
            for(const auto& sample:samples) {
                const auto& pose=sample.point.tcpPose;const Eigen::Quaterniond q(pose.linear());
                auto point=controls[int(sample.move)].toObject();
                point["position_m"]=QJsonArray{pose.translation().x(),pose.translation().y(),pose.translation().z()};
                point["quaternion_xyzw"]=QJsonArray{q.x(),q.y(),q.z(),q.w()};points.append(point);
            }
            preview["cnt_algorithm_version"]=m_widget.trajectoryInterpolation()=="linear"?"linear-v1":
                fanucDemoVersion(m_widget.trajectoryInterpolation());
            preview["cnt_model_sha256"]="";
            preview["cnt_local_corners"]=localCornerReport(calibration);
            preview["cnt_reference_speed_clamped"]=double(calibration.referenceSpeedClamped);
            preview["cnt_preview_points"]=points;preview["cnt_blended_corners"]=int(corners);
            preview["cnt_calibrated_windows"]=double(calibration.appliedWindows);
            m_widget.setProperty("cntCalibratedPreviewWindows",double(calibration.appliedWindows));
            saveSelection(record);
            preview["preserve_preview_visibility"]=!persistSelection;
            if(!viewport->showProgramTrajectory(preview,error))throw std::runtime_error(error.toStdString());
            m_previewId=id;
            m_widget.setTrajectoryStatus(QStringLiteral("FANUC 轨迹已更新 · %1 · %2 · %3 个平滑转角 · 绿色为工件首次交点")
                .arg(axis.toUpper()).arg(m_widget.trajectoryInterpolation()=="linear"?QStringLiteral("直线"):m_widget.trajectoryInterpolation())
                .arg(qulonglong(corners)));
            return true;
        } catch(const std::exception& exception) {
            viewport->showProgramTrajectory({},error);m_previewId.clear();
            m_widget.setTrajectoryStatus(QStringLiteral("轨迹显示失败：%1").arg(QString::fromUtf8(exception.what())));return false;
        }
    }

    void NativeRunModuleController::loadTrajectory(const QString& trajectoryId)
    {
        invalidatePlayback();
        if(loadCoordinatedTrajectory(trajectoryId)) return;
        // Rebuild the preview with the current algorithm before preparing execution;
        // a matching trajectory ID alone does not validate cached CNT geometry.
        if(!previewSelectedTrajectory(true))return;
        try {
            if(trajectoryId.isEmpty() || m_selectedRobotId.isEmpty()) throw std::runtime_error("请选择轨迹和机器人");
            std::vector<ProgramDemoMove> moves;
            rws_native_planning::StoredMotionPlan plan;
            plan.robotId=m_selectedRobotId.toStdString(); plan.id=trajectoryId.toStdString();
            const auto names=m_robotMovableJoints.value(m_selectedRobotId);
            for(const auto& name:names) plan.jointNames.push_back(name.toStdString());
            auto* viewport=m_context.motionPlanningViewport();
            auto fk=viewport ? viewport->robotForwardKinematics(m_selectedRobotId,plan.jointNames,true) : IRobotQtViewerMotionPlanningViewportPort::RobotForwardKinematics{};
            if(!fk || names.size()!=6) throw std::runtime_error("当前机器人/TCP 不支持六轴程序演示");
            if(trajectoryId.startsWith("rws.trajectory.")) {
                QJsonObject record;
                record = readRunTrajectoryRecord(m_context.document(), trajectoryId.toStdString());
                const auto frame=record.value("frame").toString();
                if(frame!="world" && frame!="user") throw std::runtime_error("轨迹坐标系无法确定，仅支持 RWS world/user");
                Eigen::Isometry3d world=Eigen::Isometry3d::Identity();
                if(frame=="user") {
                    auto pose=userCoordinateFrame(m_context.document());
                    viewport->userCoordinateFrame(pose);
                    world=coordinateTransform(pose);
                }
                const auto workpieceId = record.value("workpiece_id").toString();
                if(frame == "user" && !workpieceId.isEmpty()) {
                    const auto& objects = m_context.document().objects;
                    const auto object = std::find_if(objects.begin(), objects.end(),
                        [&](const auto& item) { return item.id == workpieceId.toStdString(); });
                    if(object == objects.end()) throw std::runtime_error("Trajectory workpiece no longer exists");
                    world = coordinateTransform(object->transform);
                }
                moves=readProgramTrajectoryMoves(record,world);
                for(const auto& move:moves) {
                    robottrajectory::TimedCartesianPoint point;point.tcpPose=move.pose;
                    plan.cartesianControlPoints.points.push_back(point);
                }
            } else {
                bool found=false;
                for(const auto& stored:rws_native_planning::MotionPlanningProjectStore::plans(m_context.document())) if(stored.id==trajectoryId.toStdString() && stored.robotId==plan.robotId) { plan=stored; found=true; break; }
                if(!found) throw std::runtime_error("轨迹已不存在");
                if(plan.jointNames.size()!=6) throw std::runtime_error("轨迹关节组必须为六轴");
                fk=viewport->robotForwardKinematics(m_selectedRobotId,plan.jointNames,true);
                if(!fk) throw std::runtime_error("轨迹关节顺序无法映射到当前机器人");
                bool mapStoredSigns=false;
                for(const auto& robot:m_context.document().robots) if(robot.id==plan.robotId)
                    mapStoredSigns=robot.sourcePath.find("4600")!=std::string::npos || robot.id.find("4600")!=std::string::npos;
                // Joint-only stored plans still use L: derive TCP controls from actual FK.
                if(plan.cartesianControlPoints.empty()) for(const auto& q:plan.trajectory.points) {
                    if(q.q.size()!=6 || !std::all_of(q.q.begin(),q.q.end(),[](double v){return std::isfinite(v);})) throw std::runtime_error("非法关节轨迹点");
                    robottrajectory::TimedCartesianPoint target; target.time=q.time; target.tcpPose=fk(mapStoredSigns ? rws_native_planning::ProjectTrajectoryInverseKinematics::irb4600RobotSystemJointValues(q.q) : q.q); plan.cartesianControlPoints.points.push_back(target);
                }
            }
            if(plan.cartesianControlPoints.empty()) throw std::runtime_error("没有可播放的控制点");
            auto uniqueNames=plan.jointNames; std::sort(uniqueNames.begin(),uniqueNames.end());
            if(uniqueNames.size()!=6 || std::adjacent_find(uniqueNames.begin(),uniqueNames.end())!=uniqueNames.end()) throw std::runtime_error("轨迹关节名称重复或不完整");
            std::vector<double> seed;
            for(const auto& name:plan.jointNames) { double v; if(!m_runService.jointValue(plan.robotId,name,v)) throw std::runtime_error("无法读取机器人当前关节"); seed.push_back(v); }
            if(moves.empty()) {
                const auto& points=plan.cartesianControlPoints.points;
                for(std::size_t i=0;i<points.size();++i) {
                    ProgramDemoMove move;move.pose=points[i].tcpPose;move.target=int(i+1);
                    if(i==0) {move.motion='J';move.speed=10;}
                    else {
                        const double dt=points[i].time-points[i-1].time;
                        if(!std::isfinite(dt) || dt<=0)throw std::runtime_error("轨迹时间必须递增");
                        move.speed=std::max(1.0,(points[i].tcpPose.translation()-points[i-1].tcpPose.translation()).norm()/dt*1000);
                        move.fine=false;
                        move.cnt=100;
                    }
                    moves.push_back(move);
                }
            }
            // Preparation owns an isolated scene/model snapshot.
            plan.trajectory.points.clear();
            const auto document=m_context.document();
            const auto projectPath=m_context.projectSession().path();
            const auto basePath=projectPath.empty()?std::filesystem::current_path():projectPath.parent_path();
            auto job=std::make_shared<Preparation>(); m_preparation=job; m_demoNames=plan.jointNames; m_demoId=trajectoryId;
            job->interpolation=m_widget.trajectoryInterpolation();
            job->frameRate=m_widget.trajectoryFrameRate();
            m_widget.setProperty("programDemoReport",QByteArray());
            std::thread([job,plan,document,fk,seed,basePath,moves]() mutable {
                try {
                    job->result=ProgramDemoTrajectory::prepare(document,basePath,plan.robotId,plan.jointNames,
                        moves,seed,fk,job->frameRate,[job](){return job->cancelled.load();},
                        [job](int stage,std::size_t done,std::size_t total) {
                            job->stage=stage;job->total=total;job->completed=done;
                            if(done==0 || done%500==0 || done==total)
                                std::cout<<"PROGRAM_DEMO_PROGRESS stage="<<stage<<" done="<<done<<" total="<<total<<std::endl;
                        },{},false,job->interpolation=="linear"?ProgramDemoInterpolation::Linear:ProgramDemoInterpolation::LocalBezierCnt,
                        fanucDemoTiming(job->interpolation));
                    job->trajectory=std::move(job->result.trajectory);
                } catch(const std::exception& error) { job->error=QString::fromUtf8(error.what()); }
                job->done=true;
            }).detach();
            m_widget.setTrajectoryPlaybackState(true,false,false,false); m_playbackTimer->start(33);
        } catch(const std::exception& error) { m_widget.setTrajectoryStatus(QString::fromUtf8(error.what())); }
    }

    void NativeRunModuleController::startTrajectory()
    {
        if(m_demo.empty() || m_demoId!=m_widget.currentTrajectoryId()) {
            m_widget.setTrajectoryStatus(QStringLiteral("请先点击准备演示，再开始播放")); return;
        }
        stopAllAutoMotion();
        const auto runtime=m_runService.trajectorySnapshot();
        if(runtime.state==robotruntime::RobotRunExecutionState::Running && !m_runService.pauseTrajectory().success) {
            m_widget.setTrajectoryStatus(QStringLiteral("已有轨迹无法暂停，不能启动演示")); return;
        }
        auto* viewport=m_context.motionPlanningViewport();
        if(!viewport || !viewport->setRobotJointValues(m_selectedRobotId,m_demoNames,m_demo.points.front().q)) {
            m_widget.setTrajectoryStatus(QStringLiteral("无法重置到演示起点")); return;
        }
        updateRowsFromScene();
        updateCoordinatedVisuals(m_demo.points.front().q);
        viewport->clearEndEffectorTrace();
        viewport->appendEndEffectorTraceSample();
        m_traceTime=0; m_traceRevision=-1;
        viewport->requestFramePresentation();
        m_demoTime=0; m_widget.setProperty("trajectoryPlaybackTime",0.0);
        m_demoRunning=true; m_demoPaused=false; m_demoClock.start(); schedulePlaybackTick();
        m_widget.setTrajectoryPlaybackState(false,true,false,true);
    }
    void NativeRunModuleController::pauseTrajectory()
    {
        if(m_demoRunning) {
            // Freeze the last presented pose. At 50x even one unpresented frame
            // can represent seconds and must not become a jump on resume.
            m_demoTime=m_widget.property("trajectoryPlaybackTime").toDouble();
            m_demoRunning=false;m_demoPaused=true;
            m_playbackTimer->stop();
        }
        else if(m_demoPaused) {
            stopAllAutoMotion();
            const auto runtime=m_runService.trajectorySnapshot();
            if(runtime.state==robotruntime::RobotRunExecutionState::Running && !m_runService.pauseTrajectory().success) {
                m_widget.setTrajectoryStatus(QStringLiteral("其他运动无法暂停，不能继续演示")); return;
            }
            m_demoRunning=true; m_demoPaused=false; m_demoClock.restart();
            schedulePlaybackTick();
        }
        m_widget.setTrajectoryPlaybackState(false,m_demoRunning,m_demoPaused,!m_demo.empty());
    }
    void NativeRunModuleController::stopTrajectory()
    {
        if(m_preparation || m_coordinatedPreparation || m_importProcess) {
            invalidatePlayback();
            m_widget.setTrajectoryStatus(QStringLiteral("准备已取消，请重新准备演示")); return;
        }
        m_demoRunning=m_demoPaused=false;
        m_demoTime=0;
        m_playbackTimer->stop();
        m_widget.setTrajectoryPlaybackState(false,false,false,!m_demo.empty());
        m_widget.setTrajectoryStatus(QStringLiteral("演示已停止，保持当前姿态；开始将重置到演示起点，无需重新逆解"));
    }
    void NativeRunModuleController::stepTrajectory() {}
    void NativeRunModuleController::updateTrajectoryStatus() {}
    void NativeRunModuleController::schedulePlaybackTick()
    {
        const double frameNs = 1.0e9 / m_widget.trajectoryFrameRate();
        const double elapsedNs = double(m_demoClock.nsecsElapsed());
        const double nextDeadline = (std::floor(elapsedNs / frameNs) + 1.0) * frameNs;
        m_playbackTimer->start(std::max(1, int(std::ceil((nextDeadline - elapsedNs) / 1.0e6))));
    }

    void NativeRunModuleController::playbackTick()
    {
        if(coordinatedPreparationTick()) return;
        if(m_preparation) {
            auto job=m_preparation;
            const QString stages[]={QStringLiteral("计算 FANUC 8 ms ITP 与 4 ms 滤波轨迹"),QStringLiteral("CPU 多构型逆解"),QStringLiteral("选择构型组合"),
                QStringLiteral("GPU 批量多构型逆解"),QStringLiteral("校验 GPU 候选与关节范围"),QStringLiteral("初始化 CUDA 逆解"),QStringLiteral("GPU 不可用，CPU 多构型逆解")};
            m_widget.setTrajectoryStatus(QStringLiteral("%1：%2 / %3；可停止").arg(stages[std::clamp(job->stage.load(),0,6)]).arg(qulonglong(job->completed.load())).arg(qulonglong(job->total.load())));
            if(!job->done) return;
            m_preparation.reset();
            if(!job->error.isEmpty()) { m_widget.setTrajectoryStatus(job->error); m_playbackTimer->stop(); m_widget.setTrajectoryPlaybackState(false,false,false,false); return; }
            m_demo=std::move(job->trajectory);
            if(auto* viewport = m_context.motionPlanningViewport()) {
                QJsonArray labels;
                const auto& samples = job->result.tcpKinematics;
                Eigen::Vector3d previous = Eigen::Vector3d::Zero();
                for(std::size_t i = 0; i < samples.size(); ++i) {
                    const auto& sample = samples[i];
                    // Keep full-resolution motion samples. Thin only the text anchors.
                    if(i && i + 1 < samples.size() && (sample.position - previous).squaredNorm() < 0.000064)
                        continue;
                    labels.append(QJsonArray{sample.position.x(), sample.position.y(), sample.position.z(),
                        sample.speed * 1000.0, sample.acceleration});
                    previous = sample.position;
                }
                viewport->setPredictedTrajectoryKinematics(labels);
            }
            QJsonArray initialJoints;for(double q:m_demo.points.front().q)initialJoints.append(q);
            QJsonArray finalJoints;for(double q:m_demo.points.back().q)finalJoints.append(q);
            const QJsonObject report{{"initial_joints",initialJoints},{"final_joints",finalJoints},{"samples",double(m_demo.points.size())},{"candidates",double(job->result.candidateCount)},
                {"ik_backend",QString::fromStdString(job->result.ikBackend)},{"ik_backend_detail",QString::fromStdString(job->result.ikBackendDetail)},
                {"gpu_batches",double(job->result.gpuBatches)},{"gpu_seed_count",double(job->result.gpuSeedCount)},{"gpu_max_batch_seed_rows",double(job->result.maxGpuBatchSeedCount)},{"ik_seconds",job->result.ikSeconds},
                {"truncated_layers",double(job->result.truncatedLayers)},{"blended_corners",double(job->result.blendedCorners)},
                {"interpolation",job->interpolation},
                {"cnt_model",job->interpolation=="linear"?"none":fanucDemoVersion(job->interpolation)},
                {"cnt_algorithm_version",job->interpolation=="linear"?"linear-v1":fanucDemoVersion(job->interpolation)},
                {"cnt_model_sha256",""},
                {"itp_period_s",0.008},{"motion_sample_period_s",0.004},{"display_fps",job->frameRate},
                {"cnt_local_corners",localCornerReport(job->result.calibration)},
                {"cnt_reference_speed_clamped",double(job->result.calibration.referenceSpeedClamped)},
                {"cnt_matched_windows",double(job->result.calibration.matchedWindows)},
                {"cnt_calibrated_windows",double(job->result.calibration.appliedWindows)},
                {"cnt_calibrated_samples",double(job->result.calibration.calibratedSamples)},
                {"cnt_outside_domain",double(job->result.calibration.outsideDomain)},
                {"cnt_extended_patches",double(job->result.calibration.extendedPatches)},
                {"cnt_incompatible_model",double(job->result.calibration.incompatibleModel)},
                {"cnt_rejected_seams",double(job->result.calibration.rejectedSeams)},
                {"cnt_max_seam_correction_m",job->result.calibration.maxSeamCorrection},
                {"max_position_error_m",job->result.maxPositionError},{"max_orientation_error_rad",job->result.maxOrientationError},
                {"max_joint_delta_rad",job->result.maxJointDelta},
                {"max_linear_joint_delta_rad",job->result.maxLinearJointDelta},
                {"max_interpolation_position_error_m",job->result.maxInterpolationPositionError},
                {"max_interpolation_orientation_error_rad",job->result.maxInterpolationOrientationError},{"duration_s",m_demo.points.back().time},
                {"mode",fanucDemoVersion(job->interpolation)}};
            const auto encoded=QJsonDocument(report).toJson(QJsonDocument::Compact);
            m_widget.setProperty("programDemoReport",encoded);
            std::cout<<"PROGRAM_DEMO_READY "<<encoded.constData()<<std::endl;
            m_widget.setTrajectoryPlaybackState(false,false,false,!m_demo.empty());
            m_widget.setTrajectoryStatus(QStringLiteral("FANUC 演示已准备 · %1 个 4 ms 样本 · %2")
                .arg(qulonglong(m_demo.points.size()))
                .arg(job->interpolation=="linear"?QStringLiteral("直线"):job->interpolation));
            m_playbackTimer->stop();
            return;
        }
        if(!m_demoRunning || m_demo.empty()) return;
        const double time=std::min(m_demoTime+m_demoClock.nsecsElapsed()/1e9*m_playbackRate,m_demo.points.back().time);
        const double previousTime=m_widget.property("trajectoryPlaybackTime").toDouble();
        m_widget.setProperty("trajectoryPlaybackTime",time);
        const auto next=std::lower_bound(m_demo.points.begin(),m_demo.points.end(),time,[](const auto& point,double t){return point.time<t;});
        auto q=(next==m_demo.points.end()?m_demo.points.back():*next).q;
        if(next!=m_demo.points.begin() && next!=m_demo.points.end()) {
            const auto& a=*(next-1); const double f=(time-a.time)/(next->time-a.time);
            for(std::size_t j=0;j<q.size();++j) q[j]=a.q[j]+(q[j]-a.q[j])*f;
        }
        auto* viewport=m_context.motionPlanningViewport();
        if(!viewport || !viewport->setRobotJointValues(m_selectedRobotId,m_demoNames,q)) { stopTrajectory(); m_widget.setTrajectoryStatus(QStringLiteral("机器人姿态更新失败，演示已停止")); return; }
        updateRowsFromScene();
        updateCoordinatedVisuals(q);
        const auto trace=viewport->endEffectorTraceState();
        if(trace.value("enabled").toBool() && trace.value("robot_id").toString()==m_selectedRobotId) {
            const double revision=trace.value("revision").toDouble();
            if(revision!=m_traceRevision) m_traceTime=previousTime;
            std::vector<std::vector<double>> traversed;
            auto first=std::upper_bound(m_demo.points.begin(),m_demo.points.end(),m_traceTime,
                [](double t,const auto& point){return t<point.time;});
            // Retain crossed simulation samples even when a high playback rate
            // advances past several corners between two GUI frames.
            if(first!=m_demo.points.begin()) {
                const auto& a=*(first-1);auto anchor=a.q;
                if(first!=m_demo.points.end() && first->time>a.time) {
                    const double f=std::clamp((m_traceTime-a.time)/(first->time-a.time),0.0,1.0);
                    for(std::size_t j=0;j<anchor.size();++j) anchor[j]+=f*(first->q[j]-a.q[j]);
                }
                traversed.push_back(std::move(anchor));
            }
            for(auto it=first;it!=m_demo.points.end() && it->time<time;++it) traversed.push_back(it->q);
            traversed.push_back(q);
            viewport->appendEndEffectorTraceJointPath(m_selectedRobotId,m_demoNames,traversed);
            viewport->appendEndEffectorTraceSample();
            m_traceRevision=viewport->endEffectorTraceState().value("revision").toDouble();
        }
        m_traceTime=time;
        viewport->requestFramePresentation();
        const bool coordinated=!m_widget.property("coordinatedMotionReport").toByteArray().isEmpty();
        m_widget.setTrajectoryStatus((coordinated?QStringLiteral("联合运动 %1 / %2 秒（同步运动学预览） · %3×"):QStringLiteral("FANUC 演示 %1 / %2 秒 · %3×")).arg(time,0,'f',2).arg(m_demo.points.back().time,0,'f',2).arg(m_playbackRate,0,'g',3));
        if(time>=m_demo.points.back().time) { m_demoRunning=false; m_demoTime=time; m_playbackTimer->stop(); }
        else schedulePlaybackTick();
        m_widget.setTrajectoryPlaybackState(false,m_demoRunning,m_demoPaused,!m_demo.empty());
    }

    void NativeRunModuleController::handleJointDisplayValueChanged(
        const QString& jointName,
        const QString& jointType,
        double displayValue)
    {
        if(m_updating || m_selectedRobotId.isEmpty() || jointName.isEmpty()) {
            return;
        }
        if(m_preparation || m_coordinatedPreparation || !m_demo.empty()) stopTrajectory();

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

    void NativeRunModuleController::handleAutoMotionChanged()
    {
        if(m_updating || m_selectedRobotId.isEmpty()) {
            return;
        }

        if(m_widget.autoMotionMode()!=0) return;
        if(m_preparation || m_coordinatedPreparation || !m_demo.empty()) stopTrajectory();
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

    void NativeRunModuleController::applyCurrentPoseAsInitial()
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

    void NativeRunModuleController::handleCollisionDetectorSelectionChanged(const QString& detectorId)
    {
        if(m_updating || detectorId.isEmpty()) {
            return;
        }

        m_selectedCollisionDetectorId = detectorId;
        IRobotQtViewerCollisionViewportPort* viewportServices = m_context.collisionViewport();
        if(viewportServices != nullptr) {
            viewportServices->setActiveCollisionDetector(detectorId);
            if(m_widget.collisionMonitoringChecked()) {
                handleCollisionMonitoringChanged(true);
                return;
            }
        }
        refreshCollisionMonitor();
    }

    bool NativeRunModuleController::prepareWorkbenchPlacement(QString& error)
    {
        if(!placeFreeformWorkpieces(m_context, false, error)) return false;
        const auto active = readRunTrajectoryRecord(m_context.document(), "rws.active_trajectory");
        const auto id = active.value("id").toString();
        refreshTrajectories();
        if(!id.isEmpty() && !active.value("hidden").toBool()) {
            QScopedValueRollback<bool> selecting(m_selectingTrajectory, true);
            m_widget.selectTrajectory("rws.trajectory." + id);
        }
        return true;
    }

    void NativeRunModuleController::handleCollisionMonitoringChanged(bool enabled)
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

        const auto id = detectorId.toStdString();
        const bool preset = id == robotEnvironmentDetectorId || id == toolWorkpieceDetectorId;
        if(enabled && preset) {
            auto monitorDocument = m_context.document();
            if(!configureRuntimeCollisionMonitor(monitorDocument, id) ||
                !viewportServices->rebuildCollisionDetectorsFromDocument(monitorDocument) ||
                !viewportServices->setActiveCollisionDetector(detectorId)) {
                viewportServices->setCollisionQueriesEnabled(false);
                emit collisionQueriesEnabledChanged(false);
                refreshCollisionMonitor();
                emit statusMessageRequested(tr("当前场景无法建立所选检测器的碰撞对。"), 5000);
                return;
            }
        }
        viewportServices->setActiveCollisionDetector(detectorId);
        viewportServices->setActiveCollisionDetectorOnly(true);
        viewportServices->setCollisionDetectorEnabled(detectorId, enabled);
        viewportServices->setCollisionQueriesEnabled(enabled);
        if(enabled && viewportServices->collisionQueriesEnabled() && preset) {
            viewportServices->refreshCollisionDetectorNearest(detectorId);
        } else if(enabled && viewportServices->collisionQueriesEnabled()) {
            const auto mutation=m_context.documentController().mutateProject(
                QStringLiteral("runtimeCollisionDistance"), ProjectDirtyPolicy::UserEdit,
                [&](simulation_project::ProjectDocumentService& service,bool& changed,std::string& error) {
                    auto& detectors=service.document().collision.detectors;
                    const auto it=std::find_if(detectors.begin(),detectors.end(),
                        [&](const auto& detector){return detector.id==detectorId.toStdString();});
                    if(it==detectors.end()){error="Selected collision detector is not in project.";return false;}
                    changed=enableRuntimeCollisionDistance(*it);
                    if(!viewportServices->updateCollisionDetectorRuntimeOptions(*it)) {
                        error="Runtime collision distance display could not be enabled.";return false;
                    }
                    return true;
                });
            if(!mutation.success)emit statusMessageRequested(mutation.message,5000);
            else viewportServices->refreshCollisionDetectorNearest(detectorId);
        }
        if(!enabled) {
            viewportServices->setCollisionGeometryVisible(false);
            m_widget.setCollisionGeometryChecked(false);
            emit collisionGeometryVisibleChanged(false);
        }
        const bool actualEnabled = viewportServices->collisionQueriesEnabled();
        emit collisionQueriesEnabledChanged(actualEnabled);
        refreshCollisionMonitor();
        if(actualEnabled != enabled)
            emit statusMessageRequested(QStringLiteral("Collision detection could not be changed."), 5000);
    }

    void NativeRunModuleController::handleCollisionGeometryVisibilityChanged(bool visible)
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

    void NativeRunModuleController::refreshRobotSelection()
    {
        QVector<NativeRunWidget::RobotItem> items;
        QStringList appendedIds;

        for(const simulation_project::RobotDesc& robot : m_context.document().robots) {
            const QString robotId = QString::fromStdString(robot.id);
            if(robotId.isEmpty() || !m_robotMovableJoints.contains(robotId)) {
                continue;
            }

            NativeRunWidget::RobotItem item;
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
            NativeRunWidget::RobotItem item;
            item.id = robotId;
            item.label = robotId;
            items.push_back(item);
        }

        m_widget.setRobots(items, m_selectedRobotId);
    }

    QString NativeRunModuleController::firstAvailableRobotId() const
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

    void NativeRunModuleController::refreshCollisionResults(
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

    QString NativeRunModuleController::preferredCollisionDetectorId() const
    {
        if(!m_selectedCollisionDetectorId.isEmpty()) {
            return m_selectedCollisionDetectorId;
        }
        return m_widget.currentCollisionDetectorId();
    }
}

namespace robot_qt_viewer {
void NativeRunModuleController::selectFreeformTrajectory()
{
    refreshTrajectories();
    previewSelectedTrajectory(false, false);
}
}
