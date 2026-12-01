#include <NativePlanning/ProjectMotionPlanning/ProjectTrajectoryRecord.h>
// Offline geometry only: no scene, IK, robot connection or execution.
#include <NativePlanning/ProjectMotionPlanning/ProgramDemoTrajectory.h>
#include <NativePlanning/MotionPlanningCore/CntTrajectorySurrogate.h>
#include <QCoreApplication>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <iostream>

using namespace rws_native_program;
int main(int argc,char** argv) {
    QCoreApplication app(argc,argv);
    try {
        if(argc!=3)throw std::runtime_error("Usage: CntParameterScan input.json output.json");
        QFile input(QString::fromLocal8Bit(argv[1]));
        if(!input.open(QIODevice::ReadOnly))throw std::runtime_error("Cannot open scan input");
        const auto source=QJsonDocument::fromJson(input.readAll()).object();
        QJsonArray programs,reference;
        const int speeds[]={100,250,500,1000,2000},cnts[]={0,25,50,75,100};
        for(auto speed:speeds)for(auto cnt:cnts) {
            QJsonArray points;
            for(const auto& p:rws_native_planning::CntTrajectorySurrogate::sample(speed,cnt,501))
                points.append(QJsonArray{p.worldMm[0],p.worldMm[1],p.worldMm[2]});
            reference.append(QJsonObject{{"speed",speed},{"cnt",cnt},{"points_mm",points}});
        }
        for(const auto& entry:source["programs"].toArray()) {
            const auto program=entry.toObject();
            const auto original=readProgramTrajectoryMoves(program["record"].toObject(),Eigen::Isometry3d::Identity());
            QJsonArray scans,controls;
            for(const auto& m:original)controls.append(QJsonArray{m.pose.translation().x()*1000,m.pose.translation().y()*1000,m.pose.translation().z()*1000});
            for(auto speed:speeds)for(auto cnt:cnts) {
                auto moves=original;
                for(auto& m:moves)if(m.motion=='L'){m.speed=speed;if(!m.fine)m.cnt=cnt;}
                std::size_t blended=0;ProgramDemoCalibration report;
                const auto sampled=ProgramDemoTrajectory::sample(moves,60,blended,{},&report,{},ProgramDemoInterpolation::LocalBezierCnt);
                if(report.appliedWindows || report.matchedWindows)throw std::runtime_error("Unexpected fixed-window overlay");
                if(!sampled.back().point.tcpPose.matrix().isApprox(moves.back().pose.matrix(),1e-10))
                    throw std::runtime_error("Final target lost");
                QJsonArray points,corners;
                for(const auto& s:sampled) {
                    const auto p=s.point.tcpPose.translation()*1000;
                    if(!p.allFinite())throw std::runtime_error("Nonfinite output");
                    points.append(QJsonArray{p.x(),p.y(),p.z(),double(s.move)});
                }
                for(const auto& c:report.localCorners)corners.append(QJsonObject{
                    {"move",double(c.move)},{"target",moves[c.move].target},{"scale_mm",c.referenceScale*1000},
                    {"turn",c.turn},{"requested_trim_mm",c.requestedTrim*1000},{"limit_mm",c.segmentLimit*1000},
                    {"trim_mm",c.actualTrim*1000},{"limited",c.lengthLimited},
                    // Equal-sided quadratic: closest point to its control corner is t=1/2.
                    {"corner_deviation_mm",c.actualTrim*c.turn*250}});
                scans.append(QJsonObject{{"speed",speed},{"cnt",cnt},{"blended",double(blended)},
                    {"duration_s",sampled.back().point.time},{"samples_mm",points},{"corners",corners}});
            }
            programs.append(QJsonObject{{"name",program["name"]},{"source",program["source"]},
                {"controls_mm",controls},{"scans",scans}});
            std::cout<<program["name"].toString().toStdString()<<": 25 native scans completed\n";
        }
        QFile output(QString::fromLocal8Bit(argv[2]));
        if(!output.open(QIODevice::WriteOnly))throw std::runtime_error("Cannot open scan output");
        output.write(QJsonDocument(QJsonObject{{"algorithm",ProgramDemoTrajectory::localCntAlgorithmVersion()},
            {"model_sha256",ProgramDemoTrajectory::localCntModelHash()},
            {"reference",reference},{"programs",programs}}).toJson(QJsonDocument::Compact));
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
