#include "UserCoordinateFrame.h"
#include "RobotQtViewerViewportPorts.h"
#include "SceneEntitySemantics.h"
#include "PlanningDataSource.h"
#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerDocumentController.h"
#include <SimulationProject/ProjectDocumentService.h>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robot_qt_viewer {
namespace {
QJsonObject frameState(const simulation_project::ProjectDocument& doc,const std::string& id) {
    for(const auto& ext:doc.extensions) if(ext.key=="rws.frame."+id)
        return QJsonDocument::fromJson(QByteArray::fromStdString(ext.serializedPayload)).object();
    return {};
}
}
bool coordinateFrameDeleted(const simulation_project::ProjectDocument& doc,const std::string& id) {
    return id!="world" && frameState(doc,id).value("deleted").toBool(false);
}
bool coordinateFrameVisible(const simulation_project::ProjectDocument& doc,const std::string& id) {
    return coordinateFrameVisible(doc,id,id != "world" && id != "user");
}
bool coordinateFrameVisible(const simulation_project::ProjectDocument& doc,const std::string& id,bool defaultVisible) {
    return !coordinateFrameDeleted(doc,id) && frameState(doc,id).value("visible").toBool(defaultVisible);
}
void setCoordinateFrameState(simulation_project::ProjectDocument& doc,const std::string& id,bool visible,bool deleted) {
    simulation_project::ProjectExtensionDesc ext;
    ext.key="rws.frame."+id; ext.version=1;
    ext.serializedPayload=QJsonDocument(QJsonObject{{"visible",visible},{"deleted",deleted && id!="world"}}).toJson(QJsonDocument::Compact).toStdString();
    auto it=std::find_if(doc.extensions.begin(),doc.extensions.end(),[&](const auto& e){return e.key==ext.key;});
    if(it==doc.extensions.end()) doc.extensions.push_back(ext); else *it=ext;
}
Eigen::Isometry3d coordinateTransform(const simulation_project::TransformDesc& p)
{
    Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
    t.translation() = Eigen::Vector3d(p.x,p.y,p.z);
    t.linear() = (Eigen::AngleAxisd(p.yaw,Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(p.pitch,Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(p.roll,Eigen::Vector3d::UnitX())).toRotationMatrix();
    if(!t.matrix().allFinite()) throw std::runtime_error("User frame pose must be finite");
    return t;
}
simulation_project::TransformDesc coordinatePose(const Eigen::Isometry3d& t)
{
    simulation_project::TransformDesc p;
    p.x=t.translation().x(); p.y=t.translation().y(); p.z=t.translation().z();
    const auto& r=t.linear();
    p.pitch=std::atan2(-r(2,0),std::hypot(r(0,0),r(1,0)));
    if(std::hypot(r(0,0),r(1,0))>1e-10) {
        p.roll=std::atan2(r(2,1),r(2,2)); p.yaw=std::atan2(r(1,0),r(0,0));
    } else { p.roll=0; p.yaw=std::atan2(-r(0,1),r(1,1)); }
    return p;
}
simulation_project::TransformDesc userCoordinateFrame(const simulation_project::ProjectDocument& doc)
{
    for(const auto& ext:doc.extensions) if(ext.key=="rws.user_frame") {
        const auto json=QJsonDocument::fromJson(QByteArray::fromStdString(ext.serializedPayload));
        if(ext.version!=1 || !json.isObject()) throw std::runtime_error("Invalid user frame extension");
        const auto o=json.object();
        simulation_project::TransformDesc p;
        double* fields[]={&p.x,&p.y,&p.z,&p.roll,&p.pitch,&p.yaw};
        const char* names[]={"x","y","z","roll","pitch","yaw"};
        for(int i=0;i<6;++i) {
            if(!o.value(names[i]).isDouble() || !std::isfinite(o.value(names[i]).toDouble()))
                throw std::runtime_error("Invalid user frame pose");
            *fields[i]=o.value(names[i]).toDouble();
        }
        return p;
    }
    return {};
}
bool belongsToUserFrame(const simulation_project::ProjectDocument& doc,const simulation_project::SceneObjectDesc& o)
{
    return !objectAttachment(doc,o.id) && sceneObjectRole(doc,o)=="workpiece";
}
bool stageFreeformWorkpiece(simulation_project::ProjectDocument& document, const std::string& objectId,
    bool atUserFrame, Eigen::Isometry3d& poseDelta)
{
    const auto object = std::find_if(document.objects.begin(), document.objects.end(),
        [&](const auto& entry) { return entry.id == objectId; });
    if(object == document.objects.end() || !belongsToUserFrame(document, *object)) return false;
    const auto key = "rws.freeform.placement." + objectId;
    const auto state = std::find_if(document.extensions.begin(), document.extensions.end(),
        [&](const auto& entry) { return entry.key == key; });

    const auto current = coordinateTransform(object->transform);
    if(atUserFrame) {
        if(state != document.extensions.end() || coordinateFrameDeleted(document, "user")) return false;
        const auto placement = userCoordinateFrame(document);
        const auto target = coordinateTransform(placement);
        if(target.matrix().isApprox(current.matrix(), 1e-12)) return false;
        const auto& original = object->transform;
        const auto savedPose = QJsonArray{original.x, original.y, original.z, original.roll, original.pitch, original.yaw};
        simulation_project::ProjectExtensionDesc entry;
        entry.key = key;
        entry.version = 1;
        entry.serializedPayload = QJsonDocument(savedPose).toJson(QJsonDocument::Compact).toStdString();
        document.extensions.push_back(std::move(entry));
        poseDelta = target * current.inverse();
        object->transform = placement;
    } else {
        if(state == document.extensions.end()) return false;
        const auto savedPose = QJsonDocument::fromJson(QByteArray::fromStdString(state->serializedPayload)).array();
        if(state->version != 1 || savedPose.size() != 6 ||
            std::any_of(savedPose.begin(), savedPose.end(), [](const auto& value) { return !value.isDouble(); })) {
            throw std::runtime_error("Invalid saved freeform workpiece pose");
        }
        simulation_project::TransformDesc restored;
        restored.x = savedPose[0].toDouble();
        restored.y = savedPose[1].toDouble();
        restored.z = savedPose[2].toDouble();
        restored.roll = savedPose[3].toDouble();
        restored.pitch = savedPose[4].toDouble();
        restored.yaw = savedPose[5].toDouble();
        poseDelta = coordinateTransform(restored) * current.inverse();
        object->transform = restored;
        document.extensions.erase(state);
    }
    return true;
}

QString applyFreeformWorkpiecePlacement(RobotQtViewerDocumentContext& context,
    PlanningDataSource& source, bool atUserFrame,
    const std::function<bool(const simulation_project::ProjectDocument&)>& applyToScene)
{
    if(!source.snapshot().hasModel()) return {};
    try {
        const auto previous = context.document();
        auto candidate = previous;
        Eigen::Isometry3d poseDelta = Eigen::Isometry3d::Identity();
        if(!stageFreeformWorkpiece(candidate, source.snapshot().modelObjectId.toStdString(),
            atUserFrame, poseDelta)) return {};

        const auto dirty = context.projectSession().isDirty();
        const auto result = context.documentController().mutateProject(QStringLiteral("freeformWorkpiecePlacement"),
            ProjectDirtyPolicy::UserEdit, [&](simulation_project::ProjectDocumentService& service,
                bool& changed, std::string&) {
                service.document() = candidate;
                changed = true;
                return true;
            });
        if(!result.success) return result.message;
        if(!applyToScene(candidate)) {
            context.documentController().restoreProjectSnapshot(QStringLiteral("freeformWorkpiecePlacementRollback"),
                previous, dirty);
            return QStringLiteral("Could not apply the curve workpiece placement to the scene.");
        }
        source.rebaseUserFrame(poseDelta);
        return {};
    } catch(const std::exception& error) {
        return QString::fromUtf8(error.what());
    }
}

void changeUserCoordinateFrame(simulation_project::ProjectDocument& doc,const simulation_project::TransformDesc& pose)
{
    const Eigen::Isometry3d delta=coordinateTransform(pose)*coordinateTransform(userCoordinateFrame(doc)).inverse();
    auto candidate=doc;
    if(coordinateFrameDeleted(candidate,"user")) setCoordinateFrameState(candidate,"user",true,false);
    for(auto& object:candidate.objects) if(belongsToUserFrame(doc,object))
        object.transform=coordinatePose(delta*coordinateTransform(object.transform));
    const QJsonObject json{{"x",pose.x},{"y",pose.y},{"z",pose.z},
        {"roll",pose.roll},{"pitch",pose.pitch},{"yaw",pose.yaw}};
    simulation_project::ProjectExtensionDesc ext;
    ext.key="rws.user_frame"; ext.version=1;
    ext.serializedPayload=QJsonDocument(json).toJson(QJsonDocument::Compact).toStdString();
    auto it=std::find_if(candidate.extensions.begin(),candidate.extensions.end(),
        [](const auto& e){return e.key=="rws.user_frame";});
    if(it==candidate.extensions.end()) candidate.extensions.push_back(ext); else *it=ext;
    doc=std::move(candidate);
}
void synchronizeUserCoordinateFrame(simulation_project::ProjectDocument& doc,
    const IRobotQtViewerMotionPlanningViewportPort* viewport) {
    if(!viewport) return;
    const auto state=viewport->userCoordinateFrameState();
    if(state.isEmpty()) return;
    simulation_project::ProjectExtensionDesc ext;ext.key="rws.user_frame";ext.version=1;
    ext.serializedPayload=QJsonDocument(state).toJson(QJsonDocument::Compact).toStdString();
    auto it=std::find_if(doc.extensions.begin(),doc.extensions.end(),[](const auto& e){return e.key=="rws.user_frame";});
    if(it==doc.extensions.end())doc.extensions.push_back(ext);else *it=ext;
}

simulation_project::TransformDesc sceneObjectEditTransform(const simulation_project::ProjectDocument& doc,
    const simulation_project::SceneObjectDesc& object)
{
    if(!belongsToUserFrame(doc,object)) return object.transform;
    return coordinatePose(coordinateTransform(userCoordinateFrame(doc)).inverse()*coordinateTransform(object.transform));
}

simulation_project::TransformDesc sceneObjectWorldTransform(const simulation_project::ProjectDocument& doc,
    const simulation_project::SceneObjectDesc& object, const simulation_project::TransformDesc& edited)
{
    if(!belongsToUserFrame(doc,object)) return edited;
    return coordinatePose(coordinateTransform(userCoordinateFrame(doc))*coordinateTransform(edited));
}

}
