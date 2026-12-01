#pragma once

#include <QObject>
#include <QPointer>
#include <QString>
#include <memory>
#include <map>
#include <string>
#include <functional>
#include <SimulationProject/ProjectDocument.h>

class RobotViewport;
class QJsonObject;

// GUI commands and snapshot capture run on the GUI thread; planning uses private workers.
class RwsRemoteFeatureBridge : public QObject
{
public:
    RwsRemoteFeatureBridge(RobotViewport* viewport, const QString& directory,
        const QString& transportSession, QObject* parent);
    ~RwsRemoteFeatureBridge() override;
    std::function<bool(const simulation_project::TransformDesc&,QString&)> setUserFrame;
    std::function<bool(QString&)> commitSceneChanges;
    std::function<bool(QString&)> commitTrajectoryVisibility;

    QJsonObject execute(const QJsonObject& request);

private:
    static void write(const QString& path, const QJsonObject& object);

    QJsonObject executeScene(const QJsonObject& request);
    QJsonObject executePlanning(const QJsonObject& request);
    struct PlanningJob;
    std::map<std::string,std::shared_ptr<PlanningJob>> planningJobs_;



    QPointer<RobotViewport> viewport_;
    QString directory_;

    QString session_;

};
