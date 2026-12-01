#include <NativePlanning/ProjectMotionPlanning/ProjectTrajectoryRecord.h>
#include "NativeRunModuleController.h"
#include "NativeRunWidget.h"
#include <NativePlanning/ProjectMotionPlanning/ProgramDemoTrajectory.h>
#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerDocumentController.h"
#include "RobotQtViewerSelectionModel.h"
#include "RobotQtViewerViewportPorts.h"
#include "ViewportReloadWorkflowController.h"
#include <NativePlanning/ProjectMotionPlanning/ProjectMotionPlanning.h>
#include <NativePlanning/ProjectMotionPlanning/UserFrameBinding.h>
#include <SimulationProject/ProjectDocumentService.h>
#include <SimulationProject/RuntimePaths.h>
#include <RobotRuntime/RobotRunService.h>
#include <QJsonArray>
#include <QJsonDocument>
#include <QTimer>
#include <atomic>
#include <thread>
#include <stdexcept>
#include <cmath>
#include <algorithm>
#include <nlohmann/json.hpp>

namespace robot_qt_viewer {
using namespace rws_native_program;
namespace {
constexpr const char* templateId="builtin:cylinder-raster";
constexpr const char* visualOwner="robot-run-cylinder-raster";
std::filesystem::path basePath(RobotQtViewerDocumentContext& context) {
    return context.projectSession().path().empty()?simulation_project::RuntimePaths::applicationRoot():context.projectSession().path().parent_path();
}
void liveSeed(rws_native_planning::CoordinatedIkModel& model,IRobotQtViewerMotionPlanningViewportPort* viewport) {
    if(!viewport) throw std::runtime_error("三维视图未就绪");
    for(std::size_t i=0;i<model.seed.size();++i) {
        bool ok=false;
        model.seed[i]=viewport->robotJointValue(QString::fromStdString(model.robotId),QString::fromStdString(model.jointNames[i]),&ok);
        if(!ok) throw std::runtime_error("无法读取当前关节："+model.jointNames[i]);
        if(!std::isfinite(model.seed[i]) || model.seed[i]<model.bounds[i].lower || model.seed[i]>model.bounds[i].upper)
            throw std::runtime_error("当前关节超出 URDF 限位："+model.jointNames[i]+"；请先调整至有效姿态或添加示例模型");
    }
}
smrobot::visualization::TransformMatrix transform(const Eigen::Isometry3d& pose) {
    smrobot::visualization::TransformMatrix out;
    const Eigen::Matrix4f matrix=pose.matrix().cast<float>();
    std::copy(matrix.data(),matrix.data()+16,out.columnMajor.begin());return out;
}
smrobot::visualization::CustomMeshDesc cylinderMesh(const CylinderRasterSettings& s) {
    using namespace smrobot::visualization;
    CustomMeshDesc desc; desc.ownerId=visualOwner; desc.meshId="cylinder"; desc.name="圆柱测量工件（预览）";
    desc.mesh.normalMode=MeshNormalMode::GenerateFlat;
    const float radius=float(s.radius),height=float(s.height+2*s.bottom);
    constexpr int segments=96;
    for(int i=0;i<segments;++i) {
        const double a=2*3.141592653589793*i/segments,b=2*3.141592653589793*(i+1)/segments;
        const std::uint32_t offset=std::uint32_t(desc.mesh.positions.size());
        desc.mesh.positions.insert(desc.mesh.positions.end(),{{radius*float(std::cos(a)),radius*float(std::sin(a)),0},
            {radius*float(std::cos(b)),radius*float(std::sin(b)),0},{radius*float(std::cos(b)),radius*float(std::sin(b)),height},
            {radius*float(std::cos(a)),radius*float(std::sin(a)),height},{0,0,0},{0,0,height}});
        const Color4f color=i<3?Color4f{1,.5f,.12f,1}:Color4f{.5f,.58f,.65f,1};
        desc.mesh.colors.insert(desc.mesh.colors.end(),6,color);
        for(auto index:{0u,1u,2u,0u,2u,3u,4u,1u,0u,5u,3u,2u}) desc.mesh.indices.push_back(offset+index);
    }
    return desc;
}
smrobot::visualization::CustomMeshDesc rasterMesh(const CylinderRasterPath& path) {
    using namespace smrobot::visualization;
    CustomMeshDesc desc;desc.ownerId=visualOwner;desc.meshId="raster";desc.name="圆柱上下栅格（工件坐标）";
    desc.appearance.baseColor={.15f,.9f,.65f,1};desc.appearance.shading=MeshShadingMode::Unlit;
    desc.mesh.normalMode=MeshNormalMode::GenerateFlat;
    const auto& points=path.source.cartesianControlPoints.points;
    for(std::size_t i=1;i<points.size();++i) {
        const Eigen::Vector3d a=points[i-1].tcpPose.translation(),b=points[i].tcpPose.translation();
        const Eigen::Vector3d direction=(b-a).normalized();
        const Eigen::Vector3d u=direction.unitOrthogonal()*.0007,v=direction.cross(u);
        const std::uint32_t offset=std::uint32_t(desc.mesh.positions.size());
        const std::vector<Eigen::Vector3d> vertices={a+u,a+v,a-u,a-v,b+u,b+v,b-u,b-v};
        for(const auto& p:vertices)
            desc.mesh.positions.push_back({float(p.x()),float(p.y()),float(p.z())});
        for(std::uint32_t k=0;k<4;++k) for(auto index:{k,(k+1)%4,k+4,(k+1)%4,(k+1)%4+4,k+4}) desc.mesh.indices.push_back(offset+index);
    }
    return desc;
}
}

struct NativeRunModuleController::CoordinatedPreparation {
    std::atomic_bool cancelled{false},done{false},adjustingOrientation{false};
    std::atomic_size_t completed{0},total{0};
    rws_native_planning::CoordinatedIkModel model;
    rws_native_planning::CoordinatedIkResult result;
    std::shared_ptr<CylinderRasterPath> cylinder;
};
struct NativeRunModuleController::CoordinatedVisuals {
    rws_native_planning::CoordinatedIkModel model;
    std::vector<smrobot::visualization::CustomMeshHandle> handles;
    Eigen::Isometry3d lastWorkpiecePose = Eigen::Isometry3d::Identity();
    bool hasWorkpiecePose = false;
};

void NativeRunModuleController::cancelCoordinatedPreparation() {
    if(m_coordinatedPreparation) m_coordinatedPreparation->cancelled=true;
    m_coordinatedPreparation.reset();
}
void NativeRunModuleController::clearCoordinatedVisuals() {
    if(m_coordinatedVisuals) if(auto* view=m_context.visualizationViewport()) view->clearCustomMeshes(visualOwner);
    m_coordinatedVisuals.reset();
}
void NativeRunModuleController::updateCoordinatedVisuals(const std::vector<double>& q) {
    if(!m_coordinatedVisuals) return;
    if(auto* view=m_context.visualizationViewport()) {
        const Eigen::Isometry3d workpiece=m_coordinatedVisuals->model.forward(q).worldWorkpiece;
        // Updating an unchanged transform requests another paint, which emits
        // another state notification. Avoid this self-sustaining repaint loop.
        if(m_coordinatedVisuals->hasWorkpiecePose &&
            m_coordinatedVisuals->lastWorkpiecePose.matrix().isApprox(workpiece.matrix(),1e-10)) return;
        const auto pose=transform(workpiece);
        for(const auto& handle:m_coordinatedVisuals->handles)
            if(!view->setCustomMeshTransform(handle,pose).success) return;
        m_coordinatedVisuals->lastWorkpiecePose=workpiece;
        m_coordinatedVisuals->hasWorkpiecePose=true;
    }
}
void NativeRunModuleController::addCoordinatedExample() {
    try {
        stopAllAutoMotion();invalidatePlayback();
        const std::string id="panda_coordinated_example";
        if(std::any_of(m_context.document().robots.begin(),m_context.document().robots.end(),[&](const auto& r){return r.id==id;})) {
            selectRobot(QString::fromStdString(id));return;
        }
        auto urdf=simulation_project::RuntimePaths::dataRoot()/"robot/franka_panda_turntable/panda_with_turntable.urdf";
        if(!std::filesystem::exists(urdf)) urdf=simulation_project::RuntimePaths::sourceRoot()/"data/robot/franka_panda_turntable/panda_with_turntable.urdf";
        if(!std::filesystem::exists(urdf)) throw std::runtime_error("找不到 Panda＋转台示例 URDF");
        if(!m_context.documentViewport()) throw std::runtime_error("场景尚未就绪");
        const auto before=m_context.document(); const bool wasDirty=m_context.projectSession().isDirty();
        // A scene rebuild must preserve existing robots' live poses.
        struct LivePose {QString id;std::vector<std::string> names;std::vector<double> q;};
        std::vector<LivePose> live;
        for(auto it=m_robotMovableJoints.cbegin();it!=m_robotMovableJoints.cend();++it) {
            LivePose pose;pose.id=it.key();
            for(const auto& name:it.value()) {double q=0;if(!m_runService.jointValue(it.key().toStdString(),name.toStdString(),q))continue;
                pose.names.push_back(name.toStdString());pose.q.push_back(q);}
            live.push_back(std::move(pose));
        }
        simulation_project::RobotDesc robot;robot.id=id;robot.name="Panda＋转台（联合运动示例）";
        robot.sourceType="urdf";robot.sourcePath=urdf.generic_string();
        robot.baseTransform.y=before.robots.empty()?0:1.8*before.robots.size();
        const double seed[]={.1,-.45,.1,-1.6,.1,1.35,.4};
        for(int j=0;j<7;++j) robot.initialJoints.push_back({"panda_joint"+std::to_string(j+1),seed[j]});
        robot.initialJoints.push_back({"turntable_joint",0});
        robot.initialJoints.push_back({"panda_finger_joint1",.035});robot.initialJoints.push_back({"panda_finger_joint2",.035});
        const auto mutation=m_context.documentController().mutateProject("addCoordinatedExample",ProjectDirtyPolicy::UserEdit,
            [robot](simulation_project::ProjectDocumentService& service,bool& changed,std::string&){service.document().robots.push_back(robot);changed=true;return true;});
        if(!mutation.success) throw std::runtime_error(mutation.message.toStdString());
        const auto reload=ViewportReloadWorkflowController(m_context).reload("addCoordinatedExample");
        if(!reload.success) {
            m_context.documentController().restoreProjectSnapshot("rollbackCoordinatedExample",before,wasDirty);
            ViewportReloadWorkflowController(m_context).reload("rollbackCoordinatedExample");
            if(auto* view=m_context.motionPlanningViewport()) for(const auto& pose:live) view->setRobotJointValues(pose.id,pose.names,pose.q);
            throw std::runtime_error(reload.errorMessage.toStdString());
        }
        if(auto* view=m_context.motionPlanningViewport()) for(const auto& pose:live) view->setRobotJointValues(pose.id,pose.names,pose.q);
        std::string error;const auto model=rws_native_planning::ProjectCoordinatedKinematics::create(m_context.document(),basePath(m_context),id,"","",error);
        if(!model.forward) throw std::runtime_error(error);
        QStringList names,types;for(const auto& name:model.jointNames){names.push_back(QString::fromStdString(name));types.push_back("revolute");}
        setRobotRuntime(QString::fromStdString(id),names,types);selectRobot(QString::fromStdString(id));
        m_context.selectionModel().selectRobotLink(QString::fromStdString(id),"panda_hand_tcp");
        m_widget.setTrajectoryStatus(QStringLiteral("已添加 Panda＋转台。点击“生成并准备圆柱栅格”，完成后点击下方“开始”。"));
    } catch(const std::exception& e) {m_widget.setTrajectoryStatus(QString::fromUtf8(e.what()));}
}

void NativeRunModuleController::prepareCylinderTemplate() {
    try {
        if(m_widget.ikSolverMode()==1) throw std::runtime_error("圆柱转台模板需要联合逆解，请选择“自动判断”或“联合逆解”");
        stopAllAutoMotion();invalidatePlayback();
        std::string error;
        auto model=rws_native_planning::ProjectCoordinatedKinematics::create(m_context.document(),basePath(m_context),m_selectedRobotId.toStdString(),"","",error);
        if(!model.forward) throw std::runtime_error("当前机器人没有可用的机械臂／转台组合。请先添加 Panda＋转台示例。\n"+error);
        liveSeed(model,m_context.motionPlanningViewport());
        auto cylinder=std::make_shared<CylinderRasterPath>(makeCylinderRaster(model,m_widget.cylinderRasterSettings()));
        m_selectingTrajectory=true;m_widget.selectTrajectory(templateId);m_selectingTrajectory=false;
        beginCoordinatedPreparation(cylinder->source,model,cylinder->options,templateId,cylinder);
    } catch(const std::exception& e) {m_widget.setTrajectoryStatus(QString::fromUtf8(e.what()));}
}

bool NativeRunModuleController::loadCoordinatedTrajectory(const QString& id) {
    if(id==templateId) {prepareCylinderTemplate();return true;}
    if(m_widget.ikSolverMode()==1) return false;
    std::string error;
    auto model=rws_native_planning::ProjectCoordinatedKinematics::create(m_context.document(),basePath(m_context),m_selectedRobotId.toStdString(),"","",error);
    if(!model.forward) {
        if(m_widget.ikSolverMode()==0 && error.find("No unambiguous coordinated binding")==0) return false;
        m_widget.setTrajectoryStatus(QString::fromStdString(error));return true;
    }
    try {
        liveSeed(model,m_context.motionPlanningViewport());
        rws_native_planning::StoredMotionPlan source;
        rws_native_planning::CoordinatedIkOptions options;
        if(id.startsWith("rws.trajectory.")) {
            QJsonObject record;
            record = readRunTrajectoryRecord(m_context.document(), id.toStdString());
            if(record.isEmpty()) throw std::runtime_error("轨迹已不存在");
            const auto frame=record.value("frame").toString();
            if(frame!="user" && frame!="workpiece" && frame!="world")
                throw std::runtime_error("轨迹坐标系无法确定，仅支持用户或世界坐标系");
            if(frame=="world") options.targetFrame=rws_native_planning::CoordinatedTargetFrame::World;
            if(frame=="user") {
                const auto user=rws_native_planning::UserFrameBinding::read(m_context.document());
                Eigen::Isometry3d local=Eigen::Isometry3d::Identity();
                if(user.bound()) {
                    if(user.robotId!=model.robotId || user.link!=model.workpieceLink)
                        throw std::runtime_error("用户坐标系绑定的转台与当前机器人不一致");
                    local=user.local;
                }
                const auto owner=record.value("workpiece_id").toString();
                if(!owner.isEmpty()) {
                    const auto& objects=m_context.document().objects;
                    const auto object=std::find_if(objects.begin(),objects.end(),[&](const auto& o){return o.id==owner.toStdString();});
                    if(object==objects.end()) throw std::runtime_error("轨迹工件已不存在");
                    const auto& p=object->transform;
                    local=model.forward(model.seed).worldWorkpiece.inverse()*rws_native_planning::UserFrameBinding::pose(
                        {{"x",p.x},{"y",p.y},{"z",p.z},{"roll",p.roll},{"pitch",p.pitch},{"yaw",p.yaw}});
                }
                const auto forward=model.forward;
                model.forward=[forward,local](const auto& q) {
                    auto frames=forward(q);frames.worldWorkpiece=frames.worldWorkpiece*local;return frames;
                };
                if(model.deviceForward) {
                    const auto device=model.deviceForward;
                    model.deviceForward=[device,local](const auto& rows) {
                        auto frames=device(rows);for(auto& f:frames)f.worldWorkpiece=f.worldWorkpiece*local;return frames;
                    };
                }
            }
            source.id=id.toStdString();source.robotId=model.robotId;source.name=record.value("name").toString("工件轨迹").toStdString();
            const auto moves=readProgramTrajectoryMoves(record,Eigen::Isometry3d::Identity());
            std::size_t corners=0;
            for(const auto& sample:ProgramDemoTrajectory::sample(moves,m_widget.trajectoryFrameRate(),corners)) source.cartesianControlPoints.points.push_back(sample.point);
        } else {
            for(const auto& plan:rws_native_planning::MotionPlanningProjectStore::plans(m_context.document()))
                if(plan.id==id.toStdString() && plan.robotId==model.robotId) source=plan;
            if(source.id.empty()) throw std::runtime_error("轨迹已不存在");
            const auto metadata=nlohmann::json::parse(source.kinematicsMetadata,nullptr,false);
            if(!metadata.is_discarded() && metadata.is_object() && metadata.value("solver","")=="coordinated_qp") {
                options.targetFrame=rws_native_planning::CoordinatedTargetFrame::World;
                if(source.jointNames!=model.jointNames || source.trajectory.points.size()!=source.cartesianControlPoints.points.size())
                    throw std::runtime_error("已求解联合轨迹的关节组或时间采样与当前模型不匹配");
                options.externalPolicy=rws_native_planning::ExternalAxisPolicy::Prescribed;
                for(const auto& point:source.trajectory.points) {
                    if(point.q.size()!=model.jointNames.size()) throw std::runtime_error("联合轨迹关节列不完整");
                    options.externalPositions.emplace_back(point.q.begin()+model.armJointCount,point.q.end());
                }
            }
        }
        stopAllAutoMotion();invalidatePlayback();
        beginCoordinatedPreparation(source,model,options,id);
    } catch(const std::exception& e) {m_widget.setTrajectoryStatus(QString::fromUtf8(e.what()));}
    return true;
}

void NativeRunModuleController::beginCoordinatedPreparation(rws_native_planning::StoredMotionPlan source,
    rws_native_planning::CoordinatedIkModel model,rws_native_planning::CoordinatedIkOptions options,const QString& id,
    std::shared_ptr<CylinderRasterPath> cylinder)
{
    auto job=std::make_shared<CoordinatedPreparation>();job->model=std::move(model);job->cylinder=std::move(cylinder);
    auto document=m_context.document();const auto base=basePath(m_context);
    // The scene may retain enabled detector definitions while runtime monitoring
    // is off. Capture the same live master switch shown in the motion panel.
    const auto* collisionViewport=m_context.collisionViewport();
    const bool checkCollision=collisionViewport?collisionViewport->collisionQueriesEnabled():document.collision.query.enabled;
    // Seed independent collision state from the same live coordinates.
    for(auto& robot:document.robots) if(robot.id==job->model.robotId) for(std::size_t j=0;j<job->model.seed.size();++j) {
        auto it=std::find_if(robot.initialJoints.begin(),robot.initialJoints.end(),[&](const auto& v){return v.jointName==job->model.jointNames[j];});
        if(it==robot.initialJoints.end())robot.initialJoints.push_back({job->model.jointNames[j],job->model.seed[j]});else it->value=job->model.seed[j];
    }
    options.cancelled=[job](){return job->cancelled.load();};
    options.useGpu=qEnvironmentVariable("RWS_PROGRAM_DEMO_IK","auto")!="cpu";
    options.progress=[job](std::size_t done,std::size_t total){job->completed=done;job->total=total;};
    m_coordinatedPreparation=job;m_demoId=id;m_demoNames=job->model.jointNames;
    m_widget.setProperty("coordinatedMotionReport",QByteArray());
    std::thread([job,source,options,document,base,checkCollision]() mutable {
        try {
            rws_native_planning::ProjectPlanningRequest request;
            request.robotId=job->model.robotId;request.jointNames=job->model.jointNames;request.start=request.goal=job->model.seed;
            for(const auto& detector:document.collision.detectors) if(checkCollision && detector.enabled) {
                const bool target=std::any_of(detector.targets.begin(),detector.targets.end(),[&](const auto& t){return t.robotId==request.robotId || t.objectId==request.robotId;});
                const bool pair=std::any_of(detector.pairGenerators.begin(),detector.pairGenerators.end(),[&](const auto& p){return p.robotId==request.robotId || p.robotA==request.robotId || p.robotB==request.robotId;});
                if(target || pair) request.collisionDetectorIds.push_back(detector.id);
            }
            if(!request.collisionDetectorIds.empty()) {
                std::string error;
                std::shared_ptr<rws_native_planning::ProjectPlanningSceneSnapshot> scene=rws_native_planning::ProjectPlanningSceneBuilder::build(document,base,request,&error);
                if(!scene) throw std::runtime_error("碰撞场景："+error);
                options.validateState=[scene](const auto& q){return scene->validateState(q);};
                options.validateMotion=[scene,cancelled=options.cancelled](const auto& a,const auto& b){
                    rws_native_planning::MotionValidationOptions check;check.preserveJointTurns=true;check.maxJointStep=.01;check.cancelled=cancelled;
                    return scene->validateMotion(a,b,check);
                };
            }
            job->result=rws_native_planning::CoordinatedTrajectoryInverseKinematics::solve(source,job->model,options);
            if(!job->result.success && !job->result.cancelled && !job->cancelled && !job->cylinder) {
                const auto exactFailure=job->result.message;
                job->adjustingOrientation=true;job->completed=0;
                options.orientationPolicy=rws_native_planning::CoordinatedOrientationPolicy::PositionPriority;
                job->result=rws_native_planning::CoordinatedTrajectoryInverseKinematics::solve(source,job->model,options);
                job->result.diagnostics.push_back({"exact_orientation_attempt_failed",exactFailure});
            }
        } catch(const std::exception& e) {job->result.message=e.what();}
        job->done=true;
    }).detach();
    m_widget.setTrajectoryPlaybackState(true,false,false,false);m_playbackTimer->start(33);
}

bool NativeRunModuleController::coordinatedPreparationTick() {
    auto job=m_coordinatedPreparation;if(!job) return false;
    m_widget.setTrajectoryStatus((job->adjustingOrientation?
        QStringLiteral("联合逆解（位置优先，最小姿态调整）：%1 / %2；可停止取消"):
        QStringLiteral("联合逆解：%1 / %2；可停止取消")).arg(qulonglong(job->completed.load())).arg(qulonglong(job->total.load())));
    if(!job->done) return true;
    m_coordinatedPreparation.reset();m_playbackTimer->stop();
    if(!job->result.success || job->cancelled || job->result.plan.trajectory.empty()) {
        m_widget.setTrajectoryPlaybackState(false,false,false,false);
        m_widget.setTrajectoryStatus(QStringLiteral("联合准备失败（源点 %1）：%2").arg(qulonglong(job->result.failedSourcePoint+1)).arg(QString::fromStdString(job->result.message)));
        return true;
    }
    m_demo=std::move(job->result.plan.trajectory);
    if(job->cylinder) {
        m_coordinatedVisuals=std::make_shared<CoordinatedVisuals>();m_coordinatedVisuals->model=job->model;
        if(auto* view=m_context.visualizationViewport()) for(const auto& mesh:{cylinderMesh(job->cylinder->settings),rasterMesh(*job->cylinder)}) {
            smrobot::visualization::CustomMeshHandle handle;
            const auto result=view->upsertCustomMesh(mesh,handle);
            if(result.success) m_coordinatedVisuals->handles.push_back(handle);
            else { clearCoordinatedVisuals();m_demo.points.clear();m_widget.setTrajectoryPlaybackState(false,false,false,false);
                m_widget.setTrajectoryStatus(QStringLiteral("圆柱模板显示失败：%1").arg(QString::fromStdString(result.message)));return true; }
        }
        updateCoordinatedVisuals(job->model.seed);
    }
    QJsonArray names,start,end;
    for(const auto& name:m_demoNames) names.append(QString::fromStdString(name));
    for(double q:m_demo.points.front().q) start.append(q);
    for(double q:m_demo.points.back().q) end.append(q);
    const QJsonObject report{{"solver","coordinated_qp"},{"target_frame",job->cylinder?"workpiece":"source"},
        {"joint_names",names},{"samples",double(m_demo.points.size())},{"initial_joints",start},{"final_joints",end},
        {"max_position_error_m",job->result.maxPositionError},{"max_orientation_error_rad",job->result.maxOrientationError},
        {"orientation_adjusted",job->result.orientationAdjusted},
        {"duration_s",m_demo.points.back().time},{"collision_checked",job->result.collisionChecked},
        {"kinematics_backend",QString::fromStdString(job->result.kinematicsBackend)},
        {"gpu_batches",double(job->result.gpuBatches)}};
    m_widget.setProperty("coordinatedMotionReport",QJsonDocument(report).toJson(QJsonDocument::Compact));
    m_widget.setTrajectoryPlaybackState(false,false,false,true);
    m_widget.setTrajectoryStatus(QStringLiteral("联合运动已准备：%1 轴、%2 帧；位置误差 %3 mm，最大姿态偏差 %4°。点击“开始”。%5 %6")
        .arg(qulonglong(m_demoNames.size())).arg(qulonglong(m_demo.points.size())).arg(job->result.maxPositionError*1000,0,'g',3)
        .arg(job->result.maxOrientationError*180/std::acos(-1.0),0,'g',3)
        .arg(job->cylinder?QStringLiteral("圆柱为测量预览几何，尚未验证其碰撞。"):job->result.collisionChecked?QStringLiteral("已按配置检查碰撞。"):QStringLiteral("运动学预览，未检查碰撞。"))
        .arg(job->result.gpuBatches?QStringLiteral("GPU 运动学＋CPU QP"):QStringLiteral("CPU 运动学＋QP")));
    return true;
}
}
