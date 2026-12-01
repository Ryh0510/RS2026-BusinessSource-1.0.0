#pragma once

#include <QJsonObject>
#include <QString>

#include <Eigen/Core>
#include <optional>
#include <vector>

namespace simulation_project { struct ProjectDocument; }
namespace spraytrajectory { class SprayTrajectory; }

namespace robot_qt_viewer {
class RobotQtViewerDocumentController;

inline constexpr auto coatingTrajectorySelectionSource = "coatingProjectTrajectory";
inline constexpr char projectTrajectoryPrefix[] = "rws.trajectory.";

QString enabledCoatingTrajectory(const simulation_project::ProjectDocument& document);
void retainCoatingTrajectorySelection(const simulation_project::ProjectDocument& project,
    simulation_project::ProjectDocument& runtimeSnapshot);
bool enableCoatingTrajectory(RobotQtViewerDocumentController& controller, const QString& id, QString& error);
QString projectTrajectoryName(const QJsonObject& record, const QString& id);
void enableContinuousCoating(spraytrajectory::SprayTrajectory& trajectory);

struct CoatingProjectTrajectoryGeometry
{
    // In the same order as the trajectory's flattened points.
    std::vector<std::optional<Eigen::Vector3d>> surfaceTargets;
    int sprayAxisZSign = 0;
};

spraytrajectory::SprayTrajectory optimizedCoatingNozzleTrajectory(
    const spraytrajectory::SprayTrajectory& trajectory, const Eigen::Vector3d& offset);

bool loadCoatingProjectTrajectory(const simulation_project::ProjectDocument& document,
    const QString& id, const QJsonObject& record, spraytrajectory::SprayTrajectory& trajectory, QString& error,
    CoatingProjectTrajectoryGeometry* geometry = nullptr);
}
