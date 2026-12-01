#include "CoatingSpeedExport.h"

#include <NativePlanning/ProjectMotionPlanning/CollisionTrajectoryIo.h>
#include <QJsonArray>
#include <cmath>
#include <stdexcept>

namespace robot_qt_viewer {

QByteArray coatingSpeedTrajectoryContent(const spraytrajectory::SprayTrajectory& optimized,
    const QString& format, const QString& programName, const Eigen::Isometry3d& fileFromWorld,
    QJsonObject projectRecord, double referenceSpeedMetersPerSecond, const rws_native_program::TrajectoryConfiguration& configuration)
{
    const auto points = optimized.flattenedPoints();
    const bool fromProject = !projectRecord.isEmpty();
    const auto originals = projectRecord.value("points").toArray();
    if(fromProject && static_cast<std::size_t>(originals.size()) != points.size())
        throw std::runtime_error("Optimized point count differs from the project trajectory.");

    QJsonArray output;
    for(const auto& point : points) {
        QJsonObject entry;
        if(fromProject) {
            // Keep positions in their original frame, together with the corresponding controller metadata.
            entry = originals.at(output.size()).toObject();
        } else {
            const Eigen::Isometry3d pose = fileFromWorld * point.tcpPose;
            const auto xyz = pose.translation();
            const Eigen::Quaterniond q(pose.linear());
            entry["position_m"] = QJsonArray{xyz.x(), xyz.y(), xyz.z()};
            entry["quaternion_xyzw"] = QJsonArray{q.x(), q.y(), q.z(), q.w()};
            entry["point_type"] = point.sourcePointRole ? point.sourcePointRole :
                ((!point.sprayEnabled || point.pointType == spraytrajectory::SprayPathPointType::AirMove) ? 2 : 0);
        }
        auto source = entry.value("source").toObject();
        double velocity = point.velocity;
        if(velocity == 0.0) {
            // Untagged connector/approach speeds follow the optimizer's chord/time or reference speed.
            velocity = referenceSpeedMetersPerSecond;
            if(!output.isEmpty()) {
                const auto& previous = points[output.size() - 1];
                const double length = (point.tcpPose.translation() - previous.tcpPose.translation()).norm();
                const double dt = point.time - previous.time;
                if(length > 0.0 && dt > 0.0) velocity = length / dt;
            }
        }
        const double speed = 1000.0 * velocity;
        source["speed_mm_s"] = format == "ls" ? std::round(speed) : speed;
        if(format == "paq") {
            const double distance = point.targetDistance * 1000.0;
            const auto columns = source.value("columns").toArray();
            const double acceleration = columns.size() == 5 ? columns.at(1).toDouble() : point.acceleration * 1000.0;
            entry["spray_distance_mm"] = distance;
            source["columns"] = QJsonArray{speed, acceleration, point.time,
                entry.value("point_type").toInt(), distance};
        } else if(format == "ls" && source.value("configuration").toString().isEmpty() &&
                  entry.value("robot_solution").toObject().value("q_rad").toArray().isEmpty() &&
                  !projectRecord.value("configuration_only_from_current").toBool()) {
            // Plain Cartesian paths use the same FANUC posture template as the freeform exporter.
            source["configuration"] = QStringLiteral("N U T, 0, 0, 0");
        }
        if(!fromProject && point.hasExplicitCntValue) {
            entry["cnt"] = point.cntValue;
            if(point.isFineTermination) source["termination"] = QStringLiteral("FINE");
        }
        entry["source"] = source;
        output.append(entry);
    }
    projectRecord["points"] = output;
    return rws_native_program::exportTrajectoryFile(projectRecord, format == "paq" ? QStringLiteral("txt") : format,
        rws_native_planning::sanitizeFanucProgramName(programName), configuration).toUtf8();
}

}
