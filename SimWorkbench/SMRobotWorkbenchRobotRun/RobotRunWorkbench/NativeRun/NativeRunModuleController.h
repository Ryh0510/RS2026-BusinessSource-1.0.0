#pragma once

#include "RobotRunWorkbenchShellPort.h"

#include "RobotQtViewerEvents.h"
#include <NativePlanning/ProjectMotionPlanning/CylinderRasterTemplate.h>

#include <QElapsedTimer>
#include <QObject>
#include <QHash>
#include <QPair>
#include <QString>
#include <QStringList>
#include <QJsonObject>
#include <memory>
#include <RobotTrajectoryCore/RobotTrajectory.h>
class QTimer;
class QProcess;

class NativeRunWidget;
class CollisionResultsWidget;

namespace robotruntime
{
    class IRobotRunService;
}

namespace robot_qt_viewer
{
    class CollisionResultDocumentFacade;
    class RobotQtViewerDocumentContext;

    class NativeRunModuleController : public QObject, public RobotRunWorkbenchShellPort
    {
        Q_OBJECT

    public:
        NativeRunModuleController(
            NativeRunWidget& widget,
            RobotQtViewerDocumentContext& context,
            robotruntime::IRobotRunService& runService,
            QObject* parent = nullptr);

        ~NativeRunModuleController() override;
        bool isUpdating() const;
        QStringList movableJoints(const QString& robotId) const;
        void setAutoMotionChecked(bool checked);
        void setRobotRuntime(
            const QString& robotId,
            const QStringList& movableJoints,
            const QStringList& movableJointTypes);
        void setCollisionDetailsWidget(CollisionResultsWidget* widget);
        void setWorkbenchActive(bool active);
        bool prepareWorkbenchPlacement(QString& error);
        bool isWorkbenchActive() const;
        void selectFreeformTrajectory() override;
        void clearRuntime();
        void stopAllAutoMotion();
        void selectRobot(const QString& robotId);
        void updateRowsFromScene();
        void refreshCollisionMonitor();
        void refreshTrajectories();
        void handleRobotStateUpdated();
        void handleEvent(const RobotQtViewerEvent& event);

    signals:
        void statusMessageRequested(const QString& message, int timeoutMs);
        void collisionQueriesEnabledChanged(bool enabled);
        void collisionGeometryVisibleChanged(bool visible);

    private:
        struct AutoMotionState
        {
            bool enabled = false;
            double amplitude = 30.0;
            double speed = 1.0;
        };

        void handleRobotSelectionChanged(const QString& robotId);
        void handleJointDisplayValueChanged(
            const QString& jointName,
            const QString& jointType,
            double displayValue);
        void handleAutoMotionChanged();
        void prepareCylinderTemplate();
        void addCoordinatedExample();
        bool loadCoordinatedTrajectory(const QString& trajectoryId);
        bool coordinatedPreparationTick();
        void updateCoordinatedVisuals(const std::vector<double>& joints);
        void clearCoordinatedVisuals();
        struct CoordinatedPreparation;
        struct CoordinatedVisuals;
        void applyCurrentPoseAsInitial();
        void handleCollisionDetectorSelectionChanged(const QString& detectorId);
        void handleCollisionMonitoringChanged(bool enabled);
        void handleCollisionGeometryVisibilityChanged(bool visible);
        struct Preparation;
        void importTrajectoryFile();
        void findOptimalPlacement();
        void optimizeCurrentTrajectory();
        void exportCurrentTrajectory();
        bool previewSelectedTrajectory(bool promptDirection, bool persistSelection = true);
        void playbackTick();
        void syncTrajectoryKinematicsVisibility();
        void schedulePlaybackTick();
        void invalidatePlayback();
        void loadTrajectory(const QString& trajectoryId);
        void startTrajectory();
        void pauseTrajectory();
        void stopTrajectory();
        void stepTrajectory();
        void updateTrajectoryStatus();
        void refreshRobotSelection();
        QString firstAvailableRobotId() const;
        void refreshCollisionResults(const QString& detectorId, bool force = false);
        QString preferredCollisionDetectorId() const;

        NativeRunWidget& m_widget;
        RobotQtViewerDocumentContext& m_context;
        robotruntime::IRobotRunService& m_runService;
        CollisionResultsWidget* m_collisionDetailsWidget = nullptr;
        QString m_selectedRobotId;
        QString m_selectedCollisionDetectorId;
        QHash<QString, QStringList> m_robotMovableJoints;
        QHash<QString, QStringList> m_robotMovableJointTypes;
        QHash<QString, QHash<QString, QPair<double, double>>> m_robotJointDisplayLimits;
        QHash<QString, AutoMotionState> m_autoMotionStates;
        QElapsedTimer m_collisionResultsRefreshTimer;
        std::shared_ptr<Preparation> m_preparation;
        std::shared_ptr<CoordinatedPreparation> m_coordinatedPreparation;
        std::shared_ptr<CoordinatedVisuals> m_coordinatedVisuals;
        bool m_coordinatedVisualUpdatePending = false;
        void cancelCoordinatedPreparation();
        void beginCoordinatedPreparation(rws_native_planning::StoredMotionPlan source,
            rws_native_planning::CoordinatedIkModel model, rws_native_planning::CoordinatedIkOptions options,
            const QString& trajectoryId, std::shared_ptr<rws_native_program::CylinderRasterPath> cylinder = {});
        QTimer* m_playbackTimer = nullptr;
        QProcess* m_importProcess = nullptr;
        robottrajectory::JointTrajectory m_demo;
        std::vector<std::string> m_demoNames;
        QString m_demoId;
        QString m_previewId;
        bool m_selectingTrajectory = false;
        QElapsedTimer m_demoClock;
        double m_demoTime = 0;
        double m_playbackRate = 1;
        bool m_demoRunning = false;
        bool m_demoPaused = false;
        double m_traceTime = 0;
        double m_traceRevision = -1;
        bool m_workbenchActive = false;
        bool m_updating = false;
    };
}
