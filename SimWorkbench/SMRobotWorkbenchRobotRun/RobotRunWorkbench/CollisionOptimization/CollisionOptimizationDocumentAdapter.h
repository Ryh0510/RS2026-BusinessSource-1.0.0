#pragma once

#include "CollisionOptimizationViewModel.h"
#include <QJsonObject>
#include <QString>
#include <QVector>
#include <filesystem>
#include <optional>
#include <Eigen/Core>
#include <vector>

namespace robot_qt_viewer {
class RobotQtViewerDocumentContext;

using CollisionOptimizationImportSummary = rws_native_planning::CollisionOptimizationImportResult;
using CollisionOptimizationExportOutcome = rws_native_planning::CollisionOptimizationExportResult;
using CollisionOptimizationJobInput = rws_native_planning::CollisionOptimizationPreparedJob;

class CollisionOptimizationDocumentAdapter {
public:
    explicit CollisionOptimizationDocumentAdapter(RobotQtViewerDocumentContext& context);

    QVector<CollisionOptimizationChoice> trajectories() const;
    QString activeTrajectory() const;
    QVector<CollisionOptimizationEndpoint> endpoints(const QString& trajectory) const;
    QString robotForTrajectory(const QString& trajectory) const;

    CollisionOptimizationImportSummary importTrajectoryFile(const QString& filename, const QString& preferredRobot);
    QString importTrajectory(QJsonObject record, const QString& filename, const QString& robot);

    CollisionOptimizationOptions defaults(const QString& trajectory) const;
    bool syncCollisionEnvironment(const CollisionOptimizationOptions& options, QString* error = nullptr) const;
    void clearCollisionEnvironment(bool restoreProjectDetectors) const;

    bool previewTrajectory(const QString& id, bool active, QString& error) const;
    bool previewSpray(const CollisionOptimizationOptions& draft, const QJsonObject& layers, QString& error) const;
    void previewSprayCenter(const std::optional<Eigen::Vector3d>& center) const;
    bool previewTrajectoryRecord(const QJsonObject& record, bool active, QString& error) const;
    bool previewTcpAxis(const QString& id, const QString& axis, QString& error) const;
    void previewCandidateJoints(const CollisionOptimizationJobInput& input, const std::vector<double>& joints) const;
    void restoreInitialJoints(const CollisionOptimizationJobInput& input) const;

    CollisionOptimizationJobInput prepare(const CollisionOptimizationOptions& options) const;
    CollisionOptimizationJobInput prepareContinuation(const CollisionOptimizationOptions& options,
        const CollisionOptimizationJobInput* previous,
        const QJsonObject& lastReport) const;

    bool matches(const CollisionOptimizationJobInput& input) const;
    bool matchesSceneOnly(const CollisionOptimizationJobInput& input) const;
    QString commit(const CollisionOptimizationJobInput& input, const QJsonObject& report, bool intermediate);

    bool hasExportableTrajectory(const QString& selectedTrajectory,
        const CollisionOptimizationJobInput* latestJob) const;
    CollisionOptimizationExportOutcome exportTrajectoryToFile(const QString& targetFilePath,
        const QString& format,
        const CollisionOptimizationOptions& options,
        const CollisionOptimizationJobInput* latestJob,
        const QJsonObject& lastReport) const;

private:
    simulation_project::ProjectDocument snapshot() const;
    std::filesystem::path base() const;
    std::filesystem::path projectPath() const;
    QString selectedRobotFallback() const;
    std::vector<double> readLiveJointValues(const QString& robotId,
        const simulation_project::ProjectDocument& scene) const;

    RobotQtViewerDocumentContext& m_context;
};
} // namespace robot_qt_viewer
