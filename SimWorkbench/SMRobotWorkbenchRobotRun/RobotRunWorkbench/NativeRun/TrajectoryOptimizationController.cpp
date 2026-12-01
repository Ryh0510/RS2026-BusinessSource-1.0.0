#include <NativePlanning/ProjectMotionPlanning/ProjectTrajectoryRecord.h>
#include "NativeRunModuleController.h"
#include "NativeRunWidget.h"
#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerDocumentController.h"
#include "RobotQtViewerViewportPorts.h"
#include "UserCoordinateFrame.h"
#include <NativePlanning/ProjectMotionPlanning/TrajectoryOptimization.h>
#include <NativePlanning/ProjectMotionPlanning/ProjectMotionPlanning.h>
#include <SimulationProject/ProjectDocumentService.h>
#include <SimulationProject/RuntimePaths.h>
#include <RobotRuntime/RobotRunService.h>
#include <QDialog>
#include <QVBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <QJsonDocument>
#include <QJsonArray>
#include <QFile>
#include <QDir>
#include <QFileDialog>
#include <QStandardPaths>
#include <QUuid>
#include <QDateTime>
#include <atomic>
#include <mutex>
#include <thread>
#include <cmath>
#include <algorithm>

namespace robot_qt_viewer {
using namespace rws_native_program;
namespace {
struct OptimizationJob {
    std::atomic_bool cancel{false},done{false};
    std::mutex mutex;QString stage;QByteArray result;
    std::thread worker;
    ~OptimizationJob(){cancel=true;if(worker.joinable()){if(worker.get_id()==std::this_thread::get_id())worker.detach();else worker.join();}}
};
}
void NativeRunModuleController::optimizeCurrentTrajectory() {
    try {
        const auto selected=m_widget.currentTrajectoryId();
        if(selected.isEmpty() || m_selectedRobotId.isEmpty())throw std::runtime_error("请先加载轨迹并选择机器人");
        auto* view=m_context.motionPlanningViewport();if(!view)throw std::runtime_error("场景未就绪");
        stopAllAutoMotion();invalidatePlayback();
        auto snapshot=m_context.document();synchronizeUserCoordinateFrame(snapshot,view);
        QJsonObject record;
        record = readRunTrajectoryRecord(snapshot, selected.toStdString());
        if(record.isEmpty()) {
            for(const auto& plan:rws_native_planning::MotionPlanningProjectStore::plans(snapshot))if(plan.id==selected.toStdString()) {
                QJsonArray points;
                for(const auto& p:plan.cartesianControlPoints.points) {
                    const Eigen::Quaterniond q(p.tcpPose.linear());points.append(QJsonObject{{"position_m",QJsonArray{p.tcpPose.translation().x(),p.tcpPose.translation().y(),p.tcpPose.translation().z()}},
                        {"quaternion_xyzw",QJsonArray{q.x(),q.y(),q.z(),q.w()}},{"time_s",p.time},{"cnt",100}});
                }
                record={{"points",points},{"frame","world"},{"name",QString::fromStdString(plan.name)}};
            }
        }
        auto points=record.value("points").toArray();if(points.isEmpty())throw std::runtime_error("轨迹没有笛卡尔点，请先加载轨迹");
        double time=0;
        for(int i=0;i<points.size();++i) {
            auto p=points[i].toObject();
            if(!p.contains("time_s")) {
                if(i){const auto a=points[i-1].toObject().value("position_m").toArray(),b=p.value("position_m").toArray();double d=0;for(int j=0;j<3;++j)d+=std::pow(b[j].toDouble()-a[j].toDouble(),2);const auto s=p.value("source").toObject();const double speed=s.value("speed_mm_s").toDouble(s.value("speed_unit").toString()=="mm/sec"?s.value("speed").toDouble(500):500);time+=std::max(.035,std::sqrt(d)*1000/std::max(1.,speed));}
                p["time_s"]=time;
            } else time=p["time_s"].toDouble();
            points[i]=p;
        }
        record["points"]=points;
        QJsonArray names;for(const auto& n:m_robotMovableJoints.value(m_selectedRobotId))names.append(n);
        if(names.size()!=6)throw std::runtime_error("当前一键优化要求六轴轨迹");
        for(auto& robot:snapshot.robots)if(robot.id==m_selectedRobotId.toStdString()) {
            for(const auto& value:names) {
                const auto name=value.toString().toStdString();
                double position;
                if(!m_runService.jointValue(robot.id,name,position) || !std::isfinite(position))
                    throw std::runtime_error("Cannot read current joint: "+name);
                const auto saved=std::find_if(robot.initialJoints.begin(),robot.initialJoints.end(),
                    [&](const auto& joint){return joint.jointName==name;});
                if(saved==robot.initialJoints.end())robot.initialJoints.push_back({name,position});
                else saved->value=position;
            }
        }
        const auto detector=preferredCollisionDetectorId();if(detector.isEmpty())throw std::runtime_error("请启用原生碰撞检测器");
        auto request=record;request["version"]=1;request["robot_id"]=m_selectedRobotId;request["joint_names"]=names;request["detector_ids"]=QJsonArray{detector};
        request["configuration_only_from_current"]=true;
        request["frame"]=record.value("frame").toString("user");request["use_snapshot_seed"]=true;
        const auto clearance=record.value("collision_clearance_policy").toObject();
        request["minimum_clearance_enabled"]=clearance.value("enabled").toBool();request["minimum_clearance_m"]=clearance.value("minimum_m").toDouble();
        const auto project=m_context.projectSession().path();const auto base=project.empty()?simulation_project::RuntimePaths::applicationRoot():project.parent_path();
        const auto folder=QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation)+"/trajectory-optimization/"+QUuid::createUuid().toString(QUuid::WithoutBraces);QDir().mkpath(folder);
        const auto id=QStringLiteral("rws.trajectory.")+QUuid::createUuid().toString(QUuid::WithoutBraces);
        auto job=std::make_shared<OptimizationJob>();auto* dialog=new QDialog(&m_widget);dialog->setAttribute(Qt::WA_DeleteOnClose);dialog->setWindowTitle(QStringLiteral("一键优化当前轨迹"));dialog->setWindowModality(Qt::ApplicationModal);dialog->resize(600,200);
        auto* layout=new QVBoxLayout(dialog);auto* label=new QLabel(QStringLiteral("正在按当前关节构型求解原轨迹，并检查关节连续性与碰撞。"),dialog);label->setWordWrap(true);layout->addWidget(label);
        auto* exportButton=new QPushButton(QStringLiteral("导出候选集 free.oringe.txt…"),dialog);exportButton->setEnabled(false);layout->addWidget(exportButton);
        auto* cancelButton=new QPushButton(QStringLiteral("取消"),dialog);layout->addWidget(cancelButton);
        auto* timer=new QTimer(dialog);timer->setInterval(250);
        auto expected=std::make_shared<simulation_project::ProjectRevision>(m_context.documentController().revision());auto last=std::make_shared<double>(-1);auto stale=std::make_shared<bool>(false);
        connect(cancelButton,&QPushButton::clicked,dialog,[job,dialog](){if(job->done)dialog->close();else job->cancel=true;});
        connect(dialog,&QDialog::finished,dialog,[job](){job->cancel=true;});
        connect(&m_context.documentController(),&QObject::destroyed,dialog,[job,dialog](){job->cancel=true;dialog->close();});
        connect(exportButton,&QPushButton::clicked,dialog,[folder,dialog](){const auto path=QFileDialog::getSaveFileName(dialog,QStringLiteral("导出候选轨迹"),"free.oringe.txt",QStringLiteral("候选轨迹 (*.oringe.txt)"));if(path.isEmpty())return;QFile source(folder+"/free.oringe.txt");if(!source.open(QIODevice::ReadOnly))return;QFile out(path);if(out.open(QIODevice::WriteOnly))out.write(source.readAll());});
        connect(timer,&QTimer::timeout,dialog,[this,job,folder,id,label,exportButton,cancelButton,timer,expected,last,stale](){
            if(m_context.documentController().revision()!=*expected){*stale=true;job->cancel=true;}
            QFile file(folder+"/free.oringe.txt");
            if(!*stale && !job->cancel && file.open(QIODevice::ReadOnly)) {
                const auto snapshotBytes=file.readAll();file.close();
                auto r=QJsonDocument::fromJson(snapshotBytes).object();const double rev=r.value("revision").toDouble();
                if(!r.isEmpty() && rev>*last) {
                    r["library_id"]=id.mid(15);r["name"]=QStringLiteral("free.oringe.txt · 一键优化");r["display_name"]=r["name"];r["robot_id"]=m_selectedRobotId;
                    const auto mutation=m_context.documentController().mutateProject(QStringLiteral("trajectoryOptimizationSnapshot"),ProjectDirtyPolicy::UserEdit,
                        [id,r](simulation_project::ProjectDocumentService& service,bool& changed,std::string&){upsertRunTrajectoryRecord(service.document(), id.toStdString(), r);changed=true;return true;});
                    if(mutation.success){*expected=m_context.documentController().revision();*last=rev;refreshTrajectories();exportButton->setEnabled(true);}
                    else {job->cancel=true;*stale=true;}
                }
            }
            {std::lock_guard<std::mutex> lock(job->mutex);if(!job->stage.isEmpty())label->setText(job->stage);}
            if(job->done) {
                timer->stop();cancelButton->setText(QStringLiteral("关闭"));QJsonObject r;{std::lock_guard<std::mutex> lock(job->mutex);r=QJsonDocument::fromJson(job->result).object();}
                if(*stale)label->setText(QStringLiteral("场景已变化，优化已取消；未应用过期结果。"));
                else if(r.value("success").toBool() && !job->cancel){label->setText(QStringLiteral("连续构型验证完成，已同步到轨迹列表。原速度与CNT已保留。%1\n控制器实际CNT运动尚未认证。").arg(r.value("joint_timing_limits_satisfied").toBool()?QString():QStringLiteral("原速度下仍存在关节速度或加速度超限，未自动降速。")));m_selectingTrajectory=true;m_widget.selectTrajectory(id);m_selectingTrajectory=false;m_demo.points.clear();m_demoNames.clear();
                    for(const auto& n:r.value("joint_names").toArray())m_demoNames.push_back(n.toString().toStdString());
                    for(const auto& value:r.value("joint_points").toArray()) {const auto p=value.toObject();decltype(m_demo.points)::value_type sample;sample.time=p.value("time_s").toDouble();for(const auto& q:p.value("q_rad").toArray())sample.q.push_back(q.toDouble());m_demo.points.push_back(std::move(sample));}
                    m_demoId=id;m_widget.setTrajectoryPlaybackState(false,false,false,!m_demo.empty());}
                else label->setText(QStringLiteral("未通过最终验收：%1\n原轨迹保留。").arg(r.value("error").toString(r.value("failure_reason").toString())));
            }
        });
        const auto bytes=QJsonDocument(request).toJson(QJsonDocument::Compact).toStdString();
        job->worker=std::thread([job,snapshot=std::move(snapshot),base,bytes,folder]() {
            const auto events=[job](const std::string& s){const auto e=QJsonDocument::fromJson(QByteArray::fromStdString(s)).object();if(e.value("type").toString()!="trajectory_optimization_progress")return;
                const QHash<QString,QString> labels{{"batch_diagnosis",QStringLiteral("整轨GPU诊断")},{"same_tcp_configurations",QStringLiteral("优先选择其他构型")},{"spherical_round_1",QStringLiteral("第一轮球形搜索")},{"spherical_round_2",QStringLiteral("第二轮球形搜索")},{"joint_velocity_acceleration",QStringLiteral("关节速度与加速度联合优化")},{"dense_gpu_path",QStringLiteral("完整插补GPU求解")},{"independent_final_replay",QStringLiteral("独立复核与OpenMP碰撞检测")},{"complete",QStringLiteral("完成")}};
                std::lock_guard<std::mutex> lock(job->mutex);job->stage=labels.value(e.value("stage").toString(),e.value("stage").toString());};
            const auto result=rws_native_planning::runTrajectoryOptimization(snapshot,base,bytes,std::filesystem::u8path(folder.toUtf8().constData()),[job](){return job->cancel.load();},events);
            {std::lock_guard<std::mutex> lock(job->mutex);job->result=QByteArray::fromStdString(result);}job->done=true;
        });
        timer->start();dialog->show();
    } catch(const std::exception& e){m_widget.setTrajectoryStatus(QStringLiteral("一键优化无法开始：%1").arg(QString::fromUtf8(e.what())));}
}
}
