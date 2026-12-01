#pragma once
#include <Eigen/Geometry>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <SimulationProject/ProjectDocument.h>
#include <algorithm>
#include <cmath>

namespace robot_qt_viewer {
inline bool trajectoryPointWorldPose(const QJsonObject& point, const Eigen::Isometry3d& frame,
    Eigen::Isometry3d& pose)
{
    const auto xyz = point.value("position_m").toArray();
    const auto q = point.value("quaternion_xyzw").toArray();
    if(xyz.size() != 3 || q.size() != 4) return false;
    for(const auto& component : xyz) if(!component.isDouble() || !std::isfinite(component.toDouble())) return false;
    for(const auto& component : q) if(!component.isDouble() || !std::isfinite(component.toDouble())) return false;
    const Eigen::Quaterniond rotation(q[3].toDouble(), q[0].toDouble(), q[1].toDouble(), q[2].toDouble());
    if(std::abs(rotation.norm() - 1.0) > 1e-5) return false;
    pose.translation() = frame * Eigen::Vector3d(xyz[0].toDouble(), xyz[1].toDouble(), xyz[2].toDouble());
    pose.linear() = frame.linear() * rotation.toRotationMatrix();
    return true;
}

inline bool trajectoryTcpAxisDirection(const Eigen::Isometry3d& pose, const QString& signedAxis,
    Eigen::Vector3d& direction)
{
    const auto axis = signedAxis.toUpper();
    const int column = axis.size() == 2 ? static_cast<int>(QStringLiteral("XYZ").indexOf(axis.at(1))) : -1;
    if(column < 0 || (axis.at(0) != '+' && axis.at(0) != '-')) return false;
    direction = (axis.at(0) == '-' ? -1.0 : 1.0) * pose.linear().col(column);
    return true;
}

inline bool isCollisionResultTrajectory(const QJsonObject& trajectory)
{
    return trajectory.contains("collision_review_passed") &&
        trajectory.value("collision_spray_settings").isObject();
}

inline bool trajectoryWorldTransform(const simulation_project::ProjectDocument& document,
    const QJsonObject& trajectory, Eigen::Isometry3d& world, QString& error)
{
    world = Eigen::Isometry3d::Identity();
    const auto frame = trajectory.value("frame").toString();
    if(frame == "world") return true;
    if(frame != "user" && frame != "workpiece") { error = "Invalid trajectory frame"; return false; }
    const auto workpiece = trajectory.value("workpiece_id").toString();
    const bool usesNativeUserFrame = frame == "user" &&
        (isCollisionResultTrajectory(trajectory) || trajectory.value("collision_spray_preview").toBool());
    if(!usesNativeUserFrame && !workpiece.isEmpty()) {
        const auto found = std::find_if(document.objects.begin(), document.objects.end(),
            [&](const auto& object) { return object.id == workpiece.toStdString(); });
        if(found == document.objects.end()) { error = "Trajectory workpiece no longer exists"; return false; }
        const auto& pose = found->transform;
        world.translation() = Eigen::Vector3d(pose.x, pose.y, pose.z);
        world.linear() = (Eigen::AngleAxisd(pose.yaw, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(pose.pitch, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(pose.roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
    } else {
        // Legacy USER paths have no workpiece id; the planning handoff applies to
        // the managed USER workpieces as a group. Stored local poses stay intact.
        bool boundUser=false;
        for(const auto& extension:document.extensions) if(extension.key=="rws.user_frame")
            boundUser=!QJsonDocument::fromJson(QByteArray::fromStdString(extension.serializedPayload)).object().value("binding").toObject().isEmpty();
        if(!boundUser && frame=="workpiece") for(const auto& extension : document.extensions) if(extension.key == "rws.freeform_workpiece_placement") {
            const auto placement = QJsonDocument::fromJson(QByteArray::fromStdString(extension.serializedPayload)).object();
            if(placement.value("placement").toString() == "planning") return true;
        }
        for(const auto& extension : document.extensions) if(extension.key == "rws.user_frame") {
            const auto pose = QJsonDocument::fromJson(QByteArray::fromStdString(extension.serializedPayload)).object();
            world.translation() = Eigen::Vector3d(pose.value("x").toDouble(), pose.value("y").toDouble(), pose.value("z").toDouble());
            world.linear() = (Eigen::AngleAxisd(pose.value("yaw").toDouble(), Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(pose.value("pitch").toDouble(), Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(pose.value("roll").toDouble(), Eigen::Vector3d::UnitX())).toRotationMatrix();
        }
    }
    if(!world.matrix().allFinite()) { error = "Invalid trajectory placement"; return false; }
    return true;
}
}
