#pragma once
#include <NativePlanning/ProjectMotionPlanning/ProgramDemoTrajectory.h>
#include <QJsonObject>
#include <SimulationProject/ProjectDocument.h>
#include <utility>

namespace rws_native_program {
QJsonObject readRunTrajectoryRecord(const simulation_project::ProjectDocument& document, const std::string& key);
std::vector<std::pair<QString, QJsonObject>> listRunTrajectoryRecords(const simulation_project::ProjectDocument& document);
void appendRunTrajectoryRecord(simulation_project::ProjectDocument& document, const std::string& key, const QJsonObject& record);
void upsertRunTrajectoryRecord(simulation_project::ProjectDocument& document, const std::string& key, const QJsonObject& record);

std::vector<ProgramDemoMove> readProgramTrajectoryMoves(const QJsonObject& record,
    const Eigen::Isometry3d& worldFromFrame);
}
