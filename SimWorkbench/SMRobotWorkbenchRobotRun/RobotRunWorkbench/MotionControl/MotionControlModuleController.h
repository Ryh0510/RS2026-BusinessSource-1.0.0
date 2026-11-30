#pragma once

#include "RobotRunWorkbenchShellPort.h"

#include "RobotQtViewerEvents.h"

#include <QElapsedTimer>
#include <QObject>
#include <QHash>
#include <QString>
#include <QStringList>
#include <QTimer>
#include <optional>
#include <atomic>
#include <memory>
#include <MotionPlanningCore/MotionPlanning.h>
#include <functional>

class MotionControlWidget;
class CollisionResultsWidget;

namespace robotruntime
{
    class IRobotRunService;
}

namespace motion_planning
{
    struct CartesianIkResult;
    struct CylinderRasterSettings;
}

namespace robot_qt_viewer
{
    class CollisionResultDocumentFacade;
    class RobotQtViewerDocumentContext;

    class MotionControlModuleController : public QObject, public RobotRunWorkbenchShellPort
    {
        Q_OBJECT

    public:
        MotionControlModuleController(
            MotionControlWidget& widget,
            RobotQtViewerDocumentContext& context,
            robotruntime::IRobotRunService& runService,
            QObject* parent = nullptr);

        bool isUpdating() const;
        QStringList movableJoints(const QString& robotId) const;
        void setAutoMotionChecked(bool checked);
        void setRobotRuntime(
            const QString& robotId,
            const QStringList& movableJoints,
            const QStringList& movableJointTypes);
        void setCollisionDetailsWidget(CollisionResultsWidget* widget);
        void setWorkbenchActive(bool active);
        bool isWorkbenchActive() const;
        void clearRuntime();
        void stopAllAutoMotion();
        void selectRobot(const QString& robotId);
        void updateRowsFromScene();
        void refreshCollisionMonitor();
        using FreeformPlanProvider = std::function<bool(const QString&, const std::vector<std::string>&,
            motion_planning::StoredMotionPlan&, QString&)>;
        void setFreeformPlanProvider(FreeformPlanProvider provider);
        void selectFreeformTrajectory() override;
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
        void applyCurrentPoseAsInitial();
        void handleCollisionDetectorSelectionChanged(const QString& detectorId);
        void handleCollisionMonitoringChanged(bool enabled);
        void handleCollisionGeometryVisibilityChanged(bool visible);
        std::optional<motion_planning::StoredMotionPlan> selectedPlan(const QString& id) const;
        void importFreeformTrajectory(bool prepare);
        void importTrajectoryFile();
        void exportTrajectoryFile();
        void tickTrajectory();
        void updateTcpTrace();
        void updateTrajectoryPreview();
        void findTrajectoryPlacement();
        void optimizeTrajectory();
        void addCoordinatedExample();
        void prepareCylinderRaster();
        struct CylinderVisuals;
        void updateCylinderVisuals();
        void clearCylinderVisuals();
        void prepareCoordinatedTrajectory(motion_planning::StoredMotionPlan plan,
            const motion_planning::CylinderRasterSettings* cylinder = nullptr);
        void beginPreparation(std::function<motion_planning::CartesianIkResult(
            const std::shared_ptr<std::atomic_bool>&)> solve, bool storeResult = false,
            std::function<void(const motion_planning::StoredMotionPlan&)> apply = {});
        void prepareCartesianTrajectory(motion_planning::StoredMotionPlan plan);
        void loadJointTrajectory(const motion_planning::StoredMotionPlan& plan);
        void cancelPreparation();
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

        MotionControlWidget& m_widget;
        RobotQtViewerDocumentContext& m_context;
        robotruntime::IRobotRunService& m_runService;
        CollisionResultsWidget* m_collisionDetailsWidget = nullptr;
        QString m_selectedRobotId;
        QString m_selectedCollisionDetectorId;
        QHash<QString, QStringList> m_robotMovableJoints;
        QHash<QString, QStringList> m_robotMovableJointTypes;
        QHash<QString, AutoMotionState> m_autoMotionStates;
        QElapsedTimer m_collisionResultsRefreshTimer;
        QElapsedTimer m_playbackClock;
        QTimer m_playbackTimer;
        std::shared_ptr<std::atomic_bool> m_preparation;
        std::shared_ptr<CylinderVisuals> m_cylinderVisuals;
        FreeformPlanProvider m_freeformPlanProvider;
        bool m_showReferencePath = false;
        bool m_tcpTraceVisible = false;
        bool m_trajectoryNeedsReload = false;
        bool m_workbenchActive = false;
        bool m_updating = false;
    };
}
