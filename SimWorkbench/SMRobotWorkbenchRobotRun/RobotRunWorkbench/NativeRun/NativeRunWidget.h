#pragma once

#include <QVector>
#include <QWidget>
#include <NativePlanning/ProjectMotionPlanning/CylinderRasterTemplate.h>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QFrame;
class QLabel;
class QPushButton;
class QSlider;
class QSpinBox;
class QString;
class QStringList;
class QVBoxLayout;

class CollisionResultsWidget;

class NativeRunWidget : public QWidget
{
    Q_OBJECT

public:
    struct RobotItem
    {
        QString id;
        QString label;
    };

    struct CollisionDetectorItem
    {
        QString id;
        QString label;
        bool enabled = true;
        bool active = false;
    };

    struct TrajectoryItem
    {
        QString id;
        QString label;
        int middleCnt = -1;
        int transitionCnt = -1;
    };

    explicit NativeRunWidget(QWidget* parent = nullptr);

    void setRobots(const QVector<RobotItem>& robots, const QString& preferredRobotId);
    QString currentRobotId() const;
    void setRobotId(const QString& robotId);
    void setJoints(const QStringList& jointNames, const QStringList& jointTypes);
    void setJointDisplayLimits(const QString& jointName, double minimum, double maximum);
    void setJointDisplayValue(const QString& jointName, double displayValue, bool valueValid);
    void setMotionActionsEnabled(bool enabled);
    void setAutoMotionControls(bool checked, double amplitude, double speed);
    void setAutoMotionChecked(bool checked);
    bool autoMotionChecked() const;
    double autoAmplitude() const;
    double autoSpeed() const;
    bool hasRevoluteJoint() const;
    int autoMotionMode() const;
    int ikSolverMode() const;
    rws_native_program::CylinderRasterSettings cylinderRasterSettings() const;
    void setTrajectories(const QVector<TrajectoryItem>& trajectories);
    QString currentTrajectoryId() const;
    int trajectoryFrameRate() const;
    QString trajectoryInterpolation() const;
    double trajectoryPlaybackRate() const;
    int trajectoryExportMiddleCnt() const;
    int trajectoryExportTransitionCnt() const;
    void setTcpTraceChecked(bool checked);
    bool tcpSpeedVisible() const;
    bool tcpAccelerationVisible() const;
    void setTrajectoryPlaybackState(bool preparing, bool running, bool paused, bool ready);
    void selectTrajectory(const QString& id);
    void setTrajectoryStatus(const QString& status);
    void setCollisionDetectors(const QVector<CollisionDetectorItem>& detectors, const QString& preferredDetectorId);
    QString currentCollisionDetectorId() const;
    void setCollisionMonitoringChecked(bool checked);
    bool collisionMonitoringChecked() const;
    void setCollisionMonitoringAvailable(bool available);
    void setCollisionGeometryChecked(bool checked);
    void setVirtualBafflesChecked(bool checked);
    CollisionResultsWidget* collisionResultsWidget() const;

signals:
    void robotSelectionChanged(const QString& robotId);
    void jointDisplayValueChanged(const QString& jointName, const QString& jointType, double displayValue);
    void autoMotionChanged();
    void motionTemplateChanged();
    void cylinderTemplateRequested();
    void coordinatedExampleRequested();
    void applyInitialPoseRequested();
    void trajectoryLoadRequested(const QString& trajectoryId);
    void trajectoryFileRequested();
    void placementSearchRequested();
    void trajectoryOptimizationRequested();
    void collisionOptimizationRequested();
    void trajectoryExportRequested();
    void trajectorySelectionChanged();
    void trajectoryStartRequested();
    void trajectoryPauseRequested();
    void trajectoryStopRequested();
    void trajectoryStepRequested();
    void trajectoryPlaybackRateChanged(double rate);
    void tcpTraceVisibilityChanged(bool visible);
    void tcpKinematicsVisibilityChanged();
    void trajectoryInterpolationChanged();
    void collisionDetectorSelectionChanged(const QString& detectorId);
    void collisionMonitoringChanged(bool enabled);
    void collisionGeometryVisibilityChanged(bool visible);
    void virtualBafflesVisibilityChanged(bool visible);
    void collisionDetailsRequested();

private:
    struct JointControlRow
    {
        QString jointName;
        QString jointType;
        QWidget* rowWidget = nullptr;
        QSlider* slider = nullptr;
        QDoubleSpinBox* valueSpin = nullptr;
        double sliderScale = 10.0;
        bool rangeCalibrated = false;
    };

    void clearJointRows();
    void addJointRow(const QString& jointName, const QString& jointType);
    void applyRowDisplayValue(int rowIndex, double displayValue);
    bool isRevoluteJoint(const QString& jointType) const;

    QComboBox* m_robotCombo = nullptr;
    QLabel* m_jointRobotLabel = nullptr;
    QWidget* m_jointRowsWidget = nullptr;
    QVBoxLayout* m_jointRowsLayout = nullptr;
    QPushButton* m_autoMotionCheck = nullptr;
    QComboBox* m_autoMotionMode = nullptr;
    QComboBox* m_ikSolverMode = nullptr;
    QWidget* m_cylinderSettings = nullptr;
    QDoubleSpinBox* m_autoAmplitudeSpin = nullptr;
    QDoubleSpinBox* m_autoSpeedSpin = nullptr;
    QPushButton* m_applyInitialPoseButton = nullptr;
    QComboBox* m_trajectoryFps = nullptr;
    QComboBox* m_trajectoryInterpolation = nullptr;
    QDoubleSpinBox* m_trajectoryPlaybackRate = nullptr;
    QCheckBox* m_tcpTraceCheck = nullptr;
    QCheckBox* m_tcpSpeedCheck = nullptr;
    QCheckBox* m_tcpAccelerationCheck = nullptr;
    QPushButton* m_trajectoryFileButton = nullptr;
    QComboBox* m_trajectoryCombo = nullptr;
    QPushButton* m_trajectoryLoadButton = nullptr;
    QPushButton* m_placementSearchButton = nullptr;
    QPushButton* m_trajectoryOptimizationButton = nullptr;
    QPushButton* m_collisionOptimizationButton = nullptr;
    QPushButton* m_trajectoryExportButton = nullptr;
    QSpinBox* m_trajectoryMiddleCnt = nullptr;
    QSpinBox* m_trajectoryTransitionCnt = nullptr;
    QPushButton* m_trajectoryStartButton = nullptr;
    QPushButton* m_trajectoryPauseButton = nullptr;
    QPushButton* m_trajectoryStopButton = nullptr;
    QPushButton* m_trajectoryStepButton = nullptr;
    QLabel* m_trajectoryStatus = nullptr;
    QFrame* m_collisionSeparator = nullptr;
    QComboBox* m_collisionDetectorCombo = nullptr;
    QCheckBox* m_virtualBafflesCheck = nullptr;
    QPushButton* m_collisionMonitoringButton = nullptr;
    QPushButton* m_collisionGeometryButton = nullptr;
    QPushButton* m_collisionDetailsButton = nullptr;
    QLabel* m_collisionRuntimeStatus = nullptr;
    CollisionResultsWidget* m_collisionResultsWidget = nullptr;
    QVector<JointControlRow> m_jointRows;
    bool m_collisionMonitoringAvailable = false;
    bool m_updatingUi = false;
};
