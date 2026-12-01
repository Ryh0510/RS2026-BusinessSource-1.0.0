#pragma once
#include <QJsonObject>
#include <QString>

namespace robot_qt_viewer {
class CaptureTrajectoryHost {
public:
    virtual ~CaptureTrajectoryHost() = default;
    virtual bool followControllerPosition(const QJsonObject& position, QString& error) = 0;
    virtual bool displayCaptureTrajectory(const QJsonObject& record, QString& error) = 0;
};
}
