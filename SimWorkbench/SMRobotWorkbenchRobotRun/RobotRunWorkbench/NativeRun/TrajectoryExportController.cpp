#include <NativePlanning/ProjectMotionPlanning/ProjectTrajectoryRecord.h>
#include "NativeRunModuleController.h"
#include "NativeRunWidget.h"
#include <NativePlanning/ProjectMotionPlanning/RobotProgramExport.h>
#include "RobotQtViewerDocumentContext.h"
#include <NativePlanning/ProjectMotionPlanning/ProjectMotionPlanning.h>
#include <NativePlanning/ProjectMotionPlanning/FanucConfiguration.h>
#include <SimulationProject/RuntimePaths.h>
#include <QFileDialog>
#include <QFileInfo>
#include <QFile>
#include <QSaveFile>
#include <QDir>
#include <QCryptographicHash>
#include <QJsonDocument>
#include <QJsonArray>
#include <QMessageBox>
#include <QRegularExpression>

namespace robot_qt_viewer {
using namespace rws_native_program;
void NativeRunModuleController::exportCurrentTrajectory() {
    try {
        const auto id=m_widget.currentTrajectoryId();
        if(id.isEmpty())throw std::runtime_error("请先加载并选择轨迹");
        const auto& document=m_context.document();QJsonObject record;
        record = readRunTrajectoryRecord(document, id.toStdString());
        if(record.isEmpty())for(const auto& plan:rws_native_planning::MotionPlanningProjectStore::plans(document))if(plan.id==id.toStdString()) {
            QJsonArray points;
            for(const auto& p:plan.cartesianControlPoints.points) {
                const Eigen::Quaterniond q(p.tcpPose.linear());
                points.append(QJsonObject{{"position_m",QJsonArray{p.tcpPose.translation().x(),p.tcpPose.translation().y(),p.tcpPose.translation().z()}},
                    {"quaternion_xyzw",QJsonArray{q.x(),q.y(),q.z(),q.w()}},{"time_s",p.time},
                    {"source",QJsonObject{{"speed_mm_s",500},{"user_frame",0},{"tool_number",1}}}});
            }
            record={{"points",points},{"frame","world"},{"name",QString::fromStdString(plan.name)},{"robot_id",QString::fromStdString(plan.robotId)}};
        }
        if(record.value("points").toArray().isEmpty())throw std::runtime_error("当前轨迹没有可导出的笛卡尔点");
        QFileDialog dialog(&m_widget,QStringLiteral("轨迹导出"));
        dialog.setAcceptMode(QFileDialog::AcceptSave);dialog.setFileMode(QFileDialog::AnyFile);
        dialog.setNameFilters({QStringLiteral("TXT 轨迹 (*.txt)"),QStringLiteral("MOD 轨迹 (*.mod)"),QStringLiteral("LS 轨迹 (*.LS)")});
        dialog.setDefaultSuffix("txt");dialog.selectFile("RWS_OUT");
        connect(&dialog,&QFileDialog::filterSelected,&dialog,[&dialog](const QString& filter){dialog.setDefaultSuffix(filter.startsWith("LS")?"LS":filter.startsWith("MOD")?"mod":"txt");});
        if(dialog.exec()!=QDialog::Accepted || dialog.selectedFiles().isEmpty())return;
        const auto filter=dialog.selectedNameFilter();const QString format=filter.startsWith("LS")?"ls":filter.startsWith("MOD")?"mod":"txt";
        auto path=dialog.selectedFiles().first();
        if(QFileInfo(path).suffix().compare(format,Qt::CaseInsensitive)!=0) {
            const auto info=QFileInfo(path);const auto suffix=info.suffix().toLower();
            path=(suffix=="txt" || suffix=="mod" || suffix=="ls")?info.dir().filePath(info.completeBaseName()+"."+format):path+"."+format;
            if(QFileInfo::exists(path) && QMessageBox::question(&m_widget,QStringLiteral("覆盖文件"),QStringLiteral("文件已存在，是否覆盖？\n%1").arg(path))!=QMessageBox::Yes)return;
        }
        TrajectoryConfiguration resolver;
        const auto robotId=record.value("robot_id").toString(m_selectedRobotId);
        const auto project=m_context.projectSession().path();const auto base=project.empty()?simulation_project::RuntimePaths::applicationRoot():project.parent_path();
        for(const auto& robot:document.robots)if(robot.id==robotId.toStdString()) {
            QString source=QString::fromStdString(robot.sourcePath);
            if(QFileInfo(source).isRelative())source=QDir(QString::fromStdString(base.u8string())).filePath(source);
            const auto hash=[](const QString& path){QFile file(path);return file.open(QIODevice::ReadOnly)?QCryptographicHash::hash(file.readAll(),QCryptographicHash::Sha256).toHex():QByteArray();};
            const auto model=hash(source),coupling=hash(source+".joint-coupling.json");
            const auto names=record.value("joint_names").toArray();QStringList joints;for(const auto& n:names)joints<<n.toString();
            if(joints.isEmpty())joints=m_robotMovableJoints.value(robotId);
            const bool original=model=="61d1ca9169278b31bcd16ef155a307b9e57cab7322e3dd48e175dfc0a4d931a4" && coupling=="4fd9f9a306263816d3ff0752587b5d7e9784f590abadb9228d4e7b0babfd26bc" && joints==QStringList{"J1","J2","J3","J4","J5","J6"};
            const bool industrial=model=="4d7c2cdd15cbcd05ce2b9b7c406f710a965d6bf01598f23163a6b059e2a7738e" && coupling=="58df4d52bbfbdc2f4336c1e9986aae4923655aa9a0e79627ff51302f2a50602c" && joints==QStringList{"joint_1","joint_2","joint_3","joint_4","joint_5","joint_6"};
            if(original || industrial)resolver=rws_native_planning::m710ControllerConfiguration;
        }
        const TrajectoryExportCnt cnt{true,m_widget.trajectoryExportMiddleCnt(),m_widget.trajectoryExportTransitionCnt()};
        const auto content=exportTrajectoryFile(record,format,QFileInfo(path).completeBaseName().toUpper(),resolver,cnt).toUtf8();
        QSaveFile out(path);if(!out.open(QIODevice::WriteOnly) || out.write(content)!=content.size() || !out.commit())throw std::runtime_error("导出文件写入失败");
        m_widget.setTrajectoryStatus(QStringLiteral("已导出 %1 个点：%2；保留原速度（未指定时默认500 mm/s）。").arg(record.value("points").toArray().size()).arg(path));
    } catch(const std::exception& e){m_widget.setTrajectoryStatus(QStringLiteral("轨迹导出失败：%1").arg(QString::fromUtf8(e.what())));}
}
}
