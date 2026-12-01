#pragma once

#include "CollisionOptimizationViewModel.h"
#include <QWidget>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QProgressBar;
class QSpinBox;
class QPushButton;
class QStackedWidget;

namespace robot_qt_viewer {
class CollisionOptimizationPanel final : public QWidget {
    Q_OBJECT
public:
    explicit CollisionOptimizationPanel(QWidget* parent);
    void setChoices(const QVector<CollisionOptimizationChoice>& choices, const QString& selected);
    void setEndpoints(const QVector<CollisionOptimizationEndpoint>& endpoints, bool preserve);
    void setImporting(bool importing);
    void applyDefaults(const CollisionOptimizationOptions& options);
    CollisionOptimizationOptions options() const;
    void setVirtualBafflesChecked(bool checked);
    void setRunning(bool running);
    void setActionAvailability(bool canResume, bool canExport);
    void setApplicationState(bool applied, bool dirty);
    QJsonObject previewLayers() const;
    void setPercent(int percent);
    void setProgressSummary(int percent, const QString& summary);
    void setResult(const QString& text);

signals:
    void tcpAxisSelected(const QString& signedAxis);
    void trajectoryChanged(const QString& id);
    void parametersEdited();
    void previewGeometryChanged();
    void applyRequested();
    void cancelApplicationRequested();
    void importRequested();
    void startRequested();
    void stopRequested();
    void pauseRequested();
    void resumeRequested();
    void exportRequested();

private:
    void updateActionStates();
    void chooseEndpoints();
    void resetPreviewLayers();

    QWidget* m_parameters = nullptr;
    QWidget* m_lockableParameters = nullptr;
    QComboBox* m_trajectory = nullptr;
    QPushButton* m_pairs = nullptr;
    QPushButton* m_import = nullptr;
    QVector<CollisionOptimizationEndpoint> m_endpoints;
    QCheckBox* m_virtualBaffles = nullptr;
    QCheckBox* m_livePreview = nullptr;
    QComboBox* m_inputKind = nullptr;
    QCheckBox* m_lowerGlobal = nullptr;
    QCheckBox* m_upperGlobal = nullptr;
    QDoubleSpinBox* m_lower = nullptr;
    QDoubleSpinBox* m_upper = nullptr;
    QSpinBox* m_middleCnt = nullptr;
    QSpinBox* m_transitionCnt = nullptr;
    QCheckBox* m_clearanceEnabled = nullptr;
    QDoubleSpinBox* m_clearance = nullptr;
    QComboBox* m_scoring = nullptr;
    QComboBox* m_sprayMode = nullptr;
    QDoubleSpinBox* m_spray = nullptr;
    QComboBox* m_sprayAxis = nullptr;
    QDoubleSpinBox* m_adjustment = nullptr;
    QComboBox* m_forwardAxis = nullptr;
    QSpinBox* m_pointRounds = nullptr;
    QDoubleSpinBox* m_stepAngle = nullptr;
    QDoubleSpinBox* m_stepDistance = nullptr;
    QDoubleSpinBox* m_rollStep = nullptr;
    QCheckBox* m_surfacePoints = nullptr;
    QCheckBox* m_surfaceLine = nullptr;
    QCheckBox* m_tcpPoints = nullptr;
    QCheckBox* m_tcpLine = nullptr;
    QPushButton* m_apply = nullptr;
    QPushButton* m_cancelApply = nullptr;
    QLabel* m_status = nullptr;
    QCheckBox* m_precisionSearchEnabled = nullptr;
    QStackedWidget* m_primaryStack = nullptr;
    QPushButton* m_start = nullptr;
    QProgressBar* m_progress = nullptr;
    QPushButton* m_stop = nullptr;
    QPushButton* m_pause = nullptr;
    QPushButton* m_resume = nullptr;
    QPushButton* m_export = nullptr;
    bool m_updatingDefaults = false;
    bool m_applied = false;
    bool m_dirty = false;
    bool m_running = false;
    bool m_importing = false;
    bool m_canResume = false;
    bool m_canExport = false;
};
} // namespace robot_qt_viewer
