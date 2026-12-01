#include <NativePlanning/ProjectMotionPlanning/ProjectTrajectoryRecord.h>
#include "NativeRunModuleController.h"
#include "NativeRunWidget.h"
#include "NativePlacementSearchDialog.h"
#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerViewportPorts.h"
#include "UserCoordinateFrame.h"
#include <NativePlanning/ProjectMotionPlanning/ProjectMotionPlanning.h>
#include <NativePlanning/ProjectMotionPlanning/UserFrameBinding.h>
#include <RobotRuntime/RobotRunService.h>
#include <SimulationProject/RuntimePaths.h>
#include <QJsonArray>
#include <QJsonDocument>
#include <QUuid>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robot_qt_viewer {
using namespace rws_native_program;
void NativeRunModuleController::findOptimalPlacement() {
    try {
        const auto selected=m_widget.currentTrajectoryId();
        if(selected.isEmpty() || m_selectedRobotId.isEmpty())throw std::runtime_error("请先选择机器人和轨迹");
        stopAllAutoMotion();invalidatePlayback();
        auto* view=m_context.motionPlanningViewport();if(!view)throw std::runtime_error("三维场景未就绪");
        PlacementSearchRequest request;request.document=m_context.document();synchronizeUserCoordinateFrame(request.document,view);
        request.robotId=m_selectedRobotId.toStdString();request.frameRate=m_widget.trajectoryFrameRate();
        const auto project=m_context.projectSession().path();
        request.basePath=project.empty()?simulation_project::RuntimePaths::applicationRoot():project.parent_path();
        const auto reference=coordinateTransform(userCoordinateFrame(request.document));
        if(m_widget.ikSolverMode()!=1) {
            std::string error;request.coordinated=rws_native_planning::ProjectCoordinatedKinematics::create(
                request.document,request.basePath,request.robotId,"","",error);
            if(!request.coordinated.forward && (m_widget.ikSolverMode()==2 || error.find("No unambiguous coordinated binding")!=0))
                throw std::runtime_error(error);
            if(request.coordinated.forward) {
                auto& model=request.coordinated;
                for(std::size_t j=0;j<model.jointNames.size();++j) {
                    bool ok=false;const auto q=view->robotJointValue(m_selectedRobotId,QString::fromStdString(model.jointNames[j]),&ok);
                    if(!ok || !std::isfinite(q) || q<model.bounds[j].lower || q>model.bounds[j].upper)throw std::runtime_error("当前机器人／转台姿态无效或超出限位");
                    model.seed[j]=q;
                }
                request.referenceWorkpiece=model.forward(model.seed).worldWorkpiece;
                const auto binding=rws_native_planning::UserFrameBinding::read(request.document);
                if(binding.bound() && (binding.robotId!=model.robotId || binding.link!=model.workpieceLink))
                    throw std::runtime_error("用户坐标系绑定的转台与当前机器人不一致");
            }
        }
        if(!request.coordinated.forward) {
            for(const auto& n:m_robotMovableJoints.value(m_selectedRobotId))request.names.push_back(n.toStdString());
            if(request.names.size()!=6)throw std::runtime_error("原逆解摆放搜索需要六轴机械臂；带转台的机器人请选择自动判断或联合逆解");
            request.forward=view->robotForwardKinematics(m_selectedRobotId,request.names,true);
            if(!request.forward)throw std::runtime_error("无法读取当前机器人与 TCP 模型");
            for(const auto& n:request.names){double q=0;if(!m_runService.jointValue(request.robotId,n,q))throw std::runtime_error("无法读取当前关节");request.seed.push_back(q);}
        }
        QJsonObject record;QString targetId=selected;
        if(selected.startsWith("rws.trajectory.")) {
            record = readRunTrajectoryRecord(request.document, selected.toStdString());
            if(record.isEmpty())throw std::runtime_error("轨迹已不存在，请重新选择");
            const auto frame=record.value("frame").toString();
            Eigen::Isometry3d sourceWorld=Eigen::Isometry3d::Identity();
            if(frame=="user")sourceWorld=reference;
            else if(frame=="workpiece" && request.coordinated.forward)sourceWorld=request.referenceWorkpiece;
            else if(frame!="world")throw std::runtime_error("无法确定轨迹坐标系");
            const auto owner=record.value("workpiece_id").toString();
            if(!owner.isEmpty() && frame!="world") {
                const auto& objects=request.document.objects;
                const auto obj=std::find_if(objects.begin(),objects.end(),[&](const auto& o){return o.id==owner.toStdString();});
                if(obj==objects.end() || !belongsToUserFrame(request.document,*obj))throw std::runtime_error("轨迹工件不存在或不属于用户坐标系，无法一起调整摆放");
                sourceWorld=coordinateTransform(obj->transform);
            }
            request.localMoves=readProgramTrajectoryMoves(record,reference.inverse()*sourceWorld);
            auto points=record.value("points").toArray();
            for(int i=0;i<points.size();++i) {
                auto p=points[i].toObject();const auto& t=request.localMoves[i].pose;const Eigen::Quaterniond q(t.linear());
                p["position_m"]=QJsonArray{t.translation().x(),t.translation().y(),t.translation().z()};
                p["quaternion_xyzw"]=QJsonArray{q.x(),q.y(),q.z(),q.w()};points[i]=p;
            }
            record["placement_source_frame"]=frame;record["frame"]="user";record.remove("workpiece_id");record.remove("cnt_preview_points");record["points"]=points;
        } else {
            rws_native_planning::StoredMotionPlan source;
            bool workpiece=false;
            if(selected=="builtin:cylinder-raster") {
                if(!request.coordinated.forward)throw std::runtime_error("圆柱模板摆放搜索需要联合逆解");
                const auto cylinder=makeCylinderRaster(request.coordinated,m_widget.cylinderRasterSettings());
                source=cylinder.source;request.coordinatedOptions=cylinder.options;
                request.coordinatedSource=source;workpiece=true;
                // The template's native frame is the positioner. Convert its
                // controls to the same captured USER basis as imported records.
                for(auto& p:request.coordinatedSource.cartesianControlPoints.points)p.tcpPose=reference.inverse()*request.referenceWorkpiece*p.tcpPose;
            } else {
                for(const auto& plan:rws_native_planning::MotionPlanningProjectStore::plans(request.document))
                    if(plan.id==selected.toStdString() && plan.robotId==request.robotId)source=plan;
                if(source.cartesianControlPoints.empty() && !source.trajectory.empty() && request.forward)for(const auto& p:source.trajectory.points) {
                    robottrajectory::TimedCartesianPoint target;target.time=p.time;target.tcpPose=request.forward(p.q);source.cartesianControlPoints.points.push_back(target);
                }
            }
            if(source.cartesianControlPoints.empty())throw std::runtime_error("轨迹没有可搜索的笛卡尔控制点");
            QJsonArray points;const auto& controls=source.cartesianControlPoints.points;
            for(std::size_t i=0;i<controls.size();++i) {
                ProgramDemoMove m;m.target=int(i+1);m.pose=reference.inverse()*(workpiece?request.referenceWorkpiece:Eigen::Isometry3d::Identity())*controls[i].tcpPose;
                if(i==0){m.motion='J';m.speed=10;}
                else {const auto dt=controls[i].time-controls[i-1].time;
                    if(dt<=0 || !std::isfinite(dt))throw std::runtime_error("轨迹时间必须递增");
                    m.speed=std::max(1.0,(controls[i].tcpPose.translation()-controls[i-1].tcpPose.translation()).norm()*1000/dt);}
                request.localMoves.push_back(m);const Eigen::Quaterniond q(m.pose.linear());
                points.append(QJsonObject{{"position_m",QJsonArray{m.pose.translation().x(),m.pose.translation().y(),m.pose.translation().z()}},
                    {"quaternion_xyzw",QJsonArray{q.x(),q.y(),q.z(),q.w()}},{"source",QJsonObject{{"motion",m.motion=='J'?"J":"L"},
                    {"speed",m.speed},{"speed_unit",m.motion=='J'?"%":"mm/sec"},{"termination","FINE"},{"target",m.target}}}});
            }
            const auto library=QUuid::createUuid().toString(QUuid::WithoutBraces);targetId="rws.trajectory."+library;
            record=QJsonObject{{"library_id",library},{"name",QString::fromStdString(source.name)+QStringLiteral(" · 摆放搜索")},
                {"frame","user"},{"points",points},{"status","input_unverified"}};
        }
        if(request.localMoves.empty())throw std::runtime_error("轨迹没有控制点");
        auto* dialog=new NativePlacementSearchDialog(std::move(request),m_context,record,targetId,
            [this,targetId]{invalidatePlayback();refreshTrajectories();m_widget.selectTrajectory(targetId);},&m_widget);
        dialog->setAttribute(Qt::WA_DeleteOnClose);dialog->show();
    } catch(const std::exception& e){m_widget.setTrajectoryStatus(QStringLiteral("摆放搜索无法开始：%1").arg(QString::fromUtf8(e.what())));}
}
}
