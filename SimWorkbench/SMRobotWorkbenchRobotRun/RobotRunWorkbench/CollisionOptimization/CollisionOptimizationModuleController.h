#pragma once

#include "CollisionOptimizationDocumentAdapter.h"
#include <QJsonObject>
#include <QObject>
#include <memory>
#include <optional>

class QTimer;

namespace robot_qt_viewer {
class CollisionOptimizationPanel;
struct RobotQtViewerEvent;

class CollisionOptimizationModuleController final : public QObject {
public:
    CollisionOptimizationModuleController(CollisionOptimizationPanel& panel,
        RobotQtViewerDocumentContext& context);
    ~CollisionOptimizationModuleController() override;
    void activate();
    void deactivate();
    void selectTrajectory(const QString& id);
    void handleEvent(const RobotQtViewerEvent& event);

private:
    bool refresh(bool reset = false);
    bool refreshPreview(const QString& id);
    void apply();
    void cancelApplication();
    void updatePanelActions();
    void clearTcpAxis();
    void refreshEndpoints(bool preserve);
    void importTrajectory();
    void start();
    void resume();
    void launchJob(CollisionOptimizationJobInput input, bool isResume);
    void pause();
    void stop();
    void exportTrajectory();
    void poll();
    void verifyInputs();
    const CollisionOptimizationJobInput* activeOrLatestJob() const;

    struct Task;
    RobotQtViewerDocumentContext& m_context;
    CollisionOptimizationPanel& m_panel;
    CollisionOptimizationDocumentAdapter m_document;
    QTimer* m_timer = nullptr;
    QTimer* m_axisTimer = nullptr;
    QTimer* m_previewTimer = nullptr;
    QString m_endpointRobot;
    QString m_preferredTrajectory;
    bool m_active = false;
    bool m_draftDirty = false;
    std::optional<CollisionOptimizationOptions> m_applied;
    bool m_stale = false;
    bool m_committing = false;
    std::unique_ptr<Task> m_task;
    std::optional<CollisionOptimizationJobInput> m_lastJob;
    QJsonObject m_lastReport;
    bool m_canResume = false;
};
} // namespace robot_qt_viewer
