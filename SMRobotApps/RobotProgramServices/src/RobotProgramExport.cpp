#include <NativePlanning/ProjectMotionPlanning/RobotProgramExport.h>
#include <QJsonArray>
#include <QRegularExpression>
#include <QStringList>
#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

namespace rws_native_program {
namespace {
constexpr double pi = 3.14159265358979323846;
void require(bool ok, const QString& message) {
    if(!ok) throw std::runtime_error(message.toUtf8().constData());
}
double number(const QJsonValue& value) {
    require(value.isDouble() && std::isfinite(value.toDouble()), QStringLiteral("轨迹含无效数值"));
    return value.toDouble();
}
QString real(double v) { return QString::number(v, 'g', 12); }
QString join(const std::vector<double>& values) {
    QStringList fields; for(double v:values) fields << real(v); return fields.join(',');
}
int integerField(const QJsonObject& source, const QString& key, int fallback) {
    const double v=source.value(key).toDouble(fallback);
    require(std::isfinite(v) && v>=0 && v==std::floor(v) && v<=9999, QStringLiteral("坐标系或工具编号无效"));
    return int(v);
}
// Same segment rule as Agent/tools/rws/sdk/export_cnt.py::point_cnt_groups.
// Original boundaries end segments; repair anchors must not split them.
std::vector<bool> transitionGroups(const QJsonArray& points) {
    std::vector<int> boundaries;
    const auto original=[](const QJsonObject& p){return p.value("collision_parent_edge").isNull() || !p.contains("collision_parent_edge");};
    for(int i=0;i<points.size();++i) {
        const auto p=points[i].toObject();
        if(original(p) && p.value("point_type").toInt()==1)boundaries.push_back(i);
    }
    std::vector<bool> groups(points.size(),false);
    auto ends=boundaries;ends.push_back(points.size());int start=-1;
    for(int end:ends) {
        bool transition=false,middle=false;
        for(int i=start+1;i<end;++i) {
            const auto p=points[i].toObject();if(!original(p))continue;
            transition=transition || p.value("point_type").toInt()==2;
            middle=middle || p.value("point_type").toInt()==0;
        }
        for(int i=start+1;i<end+1 && i<points.size();++i)groups[i]=transition && !middle;
        start=end;
    }
    if(!boundaries.empty() && boundaries.front()==0 && points.size()>1)groups[0]=groups[1];
    return groups;
}
}
QString exportTrajectoryFile(const QJsonObject& record, const QString& format,
    const QString& programName, const TrajectoryConfiguration& configuration,
    const TrajectoryExportCnt& cntOptions) {
    const auto kind=format.toLower();
    require(kind=="txt" || kind=="mod" || kind=="ls", QStringLiteral("不支持的导出格式"));
    const auto points=record.value("points").toArray();
    require(!points.isEmpty(), QStringLiteral("当前轨迹没有可导出的笛卡尔点"));
    const bool verifiedBranchExport=kind=="ls" && record.value("configuration_only_from_current").toBool();
    const auto requiredBranch=record.value("required_fanuc_configuration").toString();
    if(verifiedBranchExport)require(record.value("qualified").toBool() && requiredBranch.size()==5,
        QStringLiteral("轨迹尚未通过当前构型验证，无法导出LS"));
    const bool overrideCnt=kind=="ls" && cntOptions.enabled;
    if(overrideCnt)require(cntOptions.middle>=0 && cntOptions.middle<=100 && cntOptions.transition>=0 && cntOptions.transition<=100,QStringLiteral("CNT必须在0～100之间"));
    const auto groups=overrideCnt?transitionGroups(points):std::vector<bool>();
    QStringList rows, moves;
    const auto first=points.first().toObject().value("source").toObject();
    const auto frame=record.value("frame").toString("user");
    const int uf=integerField(first,"user_frame",frame=="world"?0:2), ut=integerField(first,"tool_number",1);
    if(kind=="ls") require(QRegularExpression("^[A-Z][A-Z0-9_]{0,7}$").match(programName).hasMatch(), QStringLiteral("LS 文件名必须是1～8位大写英文字母、数字或下划线，并以字母开头"));
    for(int i=0;i<points.size();++i) {
        const auto p=points[i].toObject(), source=p.value("source").toObject();
        const auto xyz=p.value("position_m").toArray(), q=p.value("quaternion_xyzw").toArray();
        require(xyz.size()==3 && q.size()==4, QStringLiteral("第%1点位姿不完整").arg(i+1));
        const std::vector<double> mm{number(xyz[0])*1000,number(xyz[1])*1000,number(xyz[2])*1000};
        Eigen::Quaterniond rotation(number(q[3]),number(q[0]),number(q[1]),number(q[2]));
        require(std::abs(rotation.norm()-1)<1e-5, QStringLiteral("第%1点四元数无效").arg(i+1)); rotation.normalize();
        const double speed=source.contains("speed_mm_s")?number(source.value("speed_mm_s")):
            source.value("speed_unit").toString()=="mm/sec"?number(source.value("speed")):500.;
        require(speed>0, QStringLiteral("第%1点速度无效").arg(i+1));
        const int role=p.value("point_type").toInt(0);
        const QString annotation=role==2?QStringLiteral("Transition offset point"):role==1?QStringLiteral("Boundary point"):QString();
        const auto termination=source.value("termination").toString();
        int cnt=p.value("cnt").toInt(100);
        if(!p.contains("cnt") && termination.startsWith("CNT"))cnt=termination.mid(3).toInt();
        require(cnt>=0 && cnt<=100,QStringLiteral("CNT必须在0～100之间"));
        const QString end=overrideCnt?"CNT"+QString::number(groups[i]?cntOptions.transition:cntOptions.middle):termination=="FINE"?"FINE":"CNT"+QString::number(cnt);
        if(kind=="txt") {
            auto columns=source.value("columns").toArray(); if(columns.size()!=5)columns=QJsonArray{speed,0,p.value("time_s").toDouble(),role,0};
            columns[0]=speed; columns[3]=role;
            // Keep source metadata/time columns; do not replace them with a retimed speed.
            if(p.contains("spray_distance_mm"))columns[4]=p.value("spray_distance_mm");
            QStringList fields;for(double v:mm)fields<<real(v);
            for(double v:{rotation.w(),rotation.x(),rotation.y(),rotation.z()})fields<<real(v);
            for(const auto& v:columns)fields<<real(number(v));rows<<fields.join(' ');
        } else if(kind=="mod") {
            auto config=source.value("configuration").toArray();if(config.size()!=4)config=QJsonArray{0,0,0,0};
            auto axes=source.value("external_axes").toArray();if(axes.size()!=6)axes=QJsonArray{9e9,9e9,9e9,9e9,9e9,9e9};
            std::vector<double> cf,ext;for(const auto& v:config)cf.push_back(number(v));for(const auto& v:axes)ext.push_back(number(v));
            const auto name=QString::number(i+1);
            rows<<"  CONST speeddata rws_speed_"+name+":=["+real(speed)+",500,5000,1000];";
            rows<<"  CONST robtarget p"+name+":=[["+join(mm)+"],["+join({rotation.w(),rotation.x(),rotation.y(),rotation.z()})+"],["+join(cf)+"],["+join(ext)+"]];";
            if(!annotation.isEmpty())rows.last()+=" ! "+annotation;
            const auto tool=source.value("tool").toString("tool0"), work=source.value("workobject").toString("wobj0");
            const QRegularExpression identifier("^[A-Za-z_][A-Za-z0-9_]*$");
            require(identifier.match(tool).hasMatch() && identifier.match(work).hasMatch(),QStringLiteral("MOD工具或工件名无效"));
            moves<<(i == 0 ? QStringLiteral("    MoveJ p") : QStringLiteral("    MoveL p"))+name+",rws_speed_"+name+","+(end=="FINE"?QString("fine"):QString("z100"))+","+tool+"\\WObj:="+work+";";
        } else {
            require(integerField(source,"user_frame",uf)==uf && integerField(source,"tool_number",ut)==ut,QStringLiteral("LS轨迹包含多个UF/UT，请分别导出"));
            QString motion;
            if(i == 0) {
                const double percent = p.value("joint_speed_percent").toDouble(
                    source.value("speed_unit").toString()=="%" ? number(source.value("speed")) : 10.0);
                require(std::isfinite(percent) && percent>0 && percent<=100,QStringLiteral("首点关节速度百分比无效"));
                motion = "J P[1] "+real(percent)+"% ";
            } else {
                require(speed==std::floor(speed) && speed>=1 && speed<=2000,QStringLiteral("第%1点原速度不能表示为整数mm/sec；为保留原速度，已停止导出").arg(i+1));
                motion = "L P["+QString::number(i+1)+"] "+QString::number(int(speed))+"mm/sec ";
            }
            QString config=source.value("configuration").toString();
            const auto solution=p.value("robot_solution").toObject();
            const auto selected=solution.value("q_rad").toArray();
            if(verifiedBranchExport)require(selected.size()==6,QStringLiteral("第%1点缺少已验证的六轴关节角").arg(i+1));
            if(!selected.isEmpty()) {
                require(bool(configuration),QStringLiteral("当前机器人模型没有已核实的FANUC构型转换，不能用原CONFIG代替所选构型"));
                std::vector<double> qs;for(const auto& v:selected)qs.push_back(number(v));config=QString::fromStdString(configuration(qs));
            } else if(p.contains("original_pose")) {
                const auto original=p.value("original_pose").toObject();
                require(original.value("position_m")==p.value("position_m") && original.value("quaternion_xyzw")==p.value("quaternion_xyzw"),QStringLiteral("已调整的位姿缺少所选关节构型，无法导出LS"));
            }
            require(QRegularExpression("^[NF] [UD] [TB], *-?[0-9]+, *-?[0-9]+, *-?[0-9]+$").match(config).hasMatch(),QStringLiteral("第%1点缺少有效FANUC CONFIG").arg(i+1));
            if(verifiedBranchExport)require(config.left(5)==requiredBranch && config==solution.value("fanuc_configuration").toString(),
                QStringLiteral("第%1点的构型与验证结果不一致，已停止导出LS").arg(i+1));
            const auto matrix=rotation.toRotationMatrix();const double c=std::hypot(matrix(0,0),matrix(1,0));
            const double pitch=std::atan2(-matrix(2,0),c);
            const double roll=c>1e-10?std::atan2(matrix(2,1),matrix(2,2)):0.;
            const double yaw=c>1e-10?std::atan2(matrix(1,0),matrix(0,0)):std::atan2(-matrix(0,1),matrix(1,1));
            const auto n=QString::number(i+1);
            if(!annotation.isEmpty())moves<<"! P["+n+"] "+annotation+" ;";
            moves<<motion+end+" ;";
            rows<<"P["+n+"]{\n GP1:\n UF : "+QString::number(uf)+", UT : "+QString::number(ut)+", CONFIG : '"+config+"',\n X = "+real(mm[0])+" mm, Y = "+real(mm[1])+" mm, Z = "+real(mm[2])+" mm,\n W = "+real(roll*180/pi)+" deg, P = "+real(pitch*180/pi)+" deg, R = "+real(yaw*180/pi)+" deg\n};";
        }
    }
    if(kind=="txt")return rows.join('\n')+'\n';
    if(kind=="mod")return "MODULE RWS_EXPORT\n"+rows.join('\n')+"\n  PROC main()\n"+moves.join('\n')+"\n  ENDPROC\nENDMODULE\n";
    moves.prepend("UTOOL_NUM="+QString::number(ut)+" ;");moves.prepend("UFRAME_NUM="+QString::number(uf)+" ;");
    for(int i=0;i<moves.size();++i)moves[i]=" "+QString::number(i+1)+": "+moves[i];
    QString result="/PROG  "+programName+"\n/ATTR\nOWNER = MNEDITOR;\nCOMMENT = \"RWS Trajectory\";\nPROG_SIZE = 0;\nVERSION = 0;\nLINE_COUNT = "+QString::number(moves.size())+";\nMEMORY_SIZE = 0;\nPROTECT = READ_WRITE;\nDEFAULT_GROUP = 1,*,*,*,*;\n/MN\n"+moves.join('\n')+"\n/POS\n"+rows.join('\n')+"\n/END\n";
    return result.replace("\n","\r\n");
}
}
