#pragma once
#include <SimulationProject/ProjectDocument.h>
#include <Eigen/Geometry>
#include <functional>
#include <QString>

namespace robot_qt_viewer {
class IRobotQtViewerMotionPlanningViewportPort;
class PlanningDataSource;
class RobotQtViewerDocumentContext;
void synchronizeUserCoordinateFrame(simulation_project::ProjectDocument& document,
    const IRobotQtViewerMotionPlanningViewportPort* viewport);
simulation_project::TransformDesc sceneObjectEditTransform(const simulation_project::ProjectDocument& document,
    const simulation_project::SceneObjectDesc& object);
simulation_project::TransformDesc sceneObjectWorldTransform(const simulation_project::ProjectDocument& document,
    const simulation_project::SceneObjectDesc& object, const simulation_project::TransformDesc& edited);
bool coordinateFrameDeleted(const simulation_project::ProjectDocument& document, const std::string& id);
bool coordinateFrameVisible(const simulation_project::ProjectDocument& document, const std::string& id);
bool coordinateFrameVisible(const simulation_project::ProjectDocument& document, const std::string& id, bool defaultVisible);
void setCoordinateFrameState(simulation_project::ProjectDocument& document, const std::string& id, bool visible, bool deleted);
// Project objects remain materialized in world coordinates for existing render,
// collision and planning consumers. Their local pose is inverse(U) * world.
Eigen::Isometry3d coordinateTransform(const simulation_project::TransformDesc& pose);
simulation_project::TransformDesc coordinatePose(const Eigen::Isometry3d& pose);
simulation_project::TransformDesc userCoordinateFrame(const simulation_project::ProjectDocument& document);
bool belongsToUserFrame(const simulation_project::ProjectDocument& document,
    const simulation_project::SceneObjectDesc& object);
// Save the modelling pose when placing the active curve workpiece at USER.
bool stageFreeformWorkpiece(simulation_project::ProjectDocument& document, const std::string& objectId,
    bool atUserFrame, Eigen::Isometry3d& poseDelta);
QString applyFreeformWorkpiecePlacement(RobotQtViewerDocumentContext& context,
    PlanningDataSource& source, bool atUserFrame,
    const std::function<bool(const simulation_project::ProjectDocument&)>& applyToScene);
void changeUserCoordinateFrame(simulation_project::ProjectDocument& document,
    const simulation_project::TransformDesc& pose);
}
