#pragma once
#include <QJsonObject>
#include <QString>
#include <functional>
#include <vector>

namespace rws_native_program {
using TrajectoryConfiguration = std::function<std::string(const std::vector<double>&)>;
struct TrajectoryExportCnt {
    bool enabled = false;
    int middle = 100;
    int transition = 100;
};
// Serialize selected control poses only. Source speed is never inferred from time_s.
QString exportTrajectoryFile(const QJsonObject& record, const QString& format,
    const QString& programName, const TrajectoryConfiguration& configuration = {},
    const TrajectoryExportCnt& cnt = {});
}
