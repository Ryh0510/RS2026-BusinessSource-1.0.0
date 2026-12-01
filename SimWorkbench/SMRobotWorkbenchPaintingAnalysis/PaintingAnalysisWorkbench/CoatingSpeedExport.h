#pragma once

#include <NativePlanning/ProjectMotionPlanning/RobotProgramExport.h>
#include <SprayTrajectoryCore/SprayTrajectory.h>

namespace robot_qt_viewer {

// A speed optimization changes point timing and commands, retaining the source poses.
QByteArray coatingSpeedTrajectoryContent(const spraytrajectory::SprayTrajectory& optimized,
    const QString& format, const QString& programName, const Eigen::Isometry3d& fileFromWorld,
    QJsonObject projectRecord, double referenceSpeedMetersPerSecond, const rws_native_program::TrajectoryConfiguration& configuration = {});

}
