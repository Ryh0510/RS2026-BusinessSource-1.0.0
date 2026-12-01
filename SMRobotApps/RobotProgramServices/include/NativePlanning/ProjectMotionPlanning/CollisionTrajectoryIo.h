#pragma once

#include <NativePlanning/ProjectMotionPlanning/RobotProgramExport.h>
#include <QByteArray>
#include <QJsonObject>
#include <QString>

namespace rws_native_planning {

QString sanitizeFanucProgramName(const QString& rawStem);

QJsonObject loadCollisionTrajectoryFile(const QString& filePath,
    const QString& frame = QStringLiteral("user"),
    double fallbackSpeedMmS = 50.0);

QByteArray exportCollisionTrajectoryContent(const QJsonObject& record,
    const QString& format,
    const QString& programName,
    const rws_native_program::TrajectoryConfiguration& configuration = {},
    const rws_native_program::TrajectoryExportCnt& cnt = {true, 100, 100},
    bool qualified = false,
    const QJsonObject& validationSummary = {},
    const QByteArray& candidateArchiveBytes = {});

} // namespace rws_native_planning
