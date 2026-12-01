#include <NativePlanning/ProjectMotionPlanning/ProjectTrajectoryRecord.h>
#include <NativePlanning/ProjectMotionPlanning/ProgramDemoTrajectory.h>
#include "WorkpieceRaycaster.h"
#include <QJsonArray>
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace rws_native_program;
using namespace rws_native_planning;
namespace {
void require(bool ok,const char* message){if(!ok)throw std::runtime_error(message);std::cout<<"PASS "<<message<<'\n';}
QJsonObject target(const char* motion,double speed,const char* units,const char* termination,int number) {
    return {{"position_m",QJsonArray{0,0,0}},{"quaternion_xyzw",QJsonArray{0,0,0,1}},
        {"motion","L"},{"source",QJsonObject{{"motion",motion},{"speed",speed},{"speed_unit",units},
            {"termination",termination},{"target",number},{"user_frame",2},{"tool_number",1}}}};
}
CartesianIkCandidate candidate(double q) {
    CartesianIkCandidate c;c.joints=std::vector<double>(6,0);c.joints[0]=q;c.turns=std::vector<int>(6,0);return c;
}
}
int main() {
    try {
        std::vector<WorkpieceRaycaster::Triangle> triangles;
        for(double z : {2.0,1.0,-3.0})triangles.push_back({Eigen::Vector3d(-1,-1,z),Eigen::Vector3d(1,-1,z),Eigen::Vector3d(0,1,z)});
        WorkpieceRaycaster rays(triangles);Eigen::Vector3d hit;
        require(rays.firstHit(Eigen::Vector3d::Zero(),Eigen::Vector3d::UnitZ(),hit) && hit.isApprox(Eigen::Vector3d(0,0,1)),"+Z selects nearest forward surface, independent of triangle order");
        require(rays.firstHit(Eigen::Vector3d::Zero(),-Eigen::Vector3d::UnitZ(),hit) && hit.isApprox(Eigen::Vector3d(0,0,-3)),"-Z ray does not reuse positive-direction intersections");
        require(!rays.firstHit(Eigen::Vector3d(10,0,0),Eigen::Vector3d::UnitZ(),hit),"A miss has no fabricated fixed-distance green point");
        Eigen::Isometry3d placement=Eigen::Isometry3d::Identity();placement.translate(Eigen::Vector3d(1.2,.6,.8));
        placement.rotate(Eigen::AngleAxisd(1.1,Eigen::Vector3d(1,2,3).normalized()));
        for(auto& triangle:triangles)for(auto& vertex:triangle)vertex=placement*vertex;
        WorkpieceRaycaster placed(triangles);
        require(placed.firstHit(placement.translation(),placement.linear()*Eigen::Vector3d::UnitZ(),hit) && hit.isApprox(placement*Eigen::Vector3d(0,0,1)),"First-hit projection follows workpiece and USER rotation/translation");
        std::vector<WorkpieceRaycaster::Triangle> layered;
        for(int i=32;i>0;--i)layered.push_back({Eigen::Vector3d(-1,-1,i),Eigen::Vector3d(1,-1,i),Eigen::Vector3d(0,1,i)});
        require(WorkpieceRaycaster(layered).firstHit(Eigen::Vector3d::Zero(),Eigen::Vector3d::UnitZ(),hit) && hit.z()==1,"BVH traversal retains nearest hit across multiple leaves");
        QJsonObject record{{"rws_motion_mode","linear_only"},{"points",QJsonArray{
            target("J",10,"%","CNT100",3),target("L",500,"mm/sec","CNT25",1),target("L",250,"mm/sec","FINE",3)}}};
        const auto parsed=readProgramTrajectoryMoves(record,Eigen::Isometry3d::Identity());
        require(parsed.size()==3 && parsed[0].motion=='J' && parsed[0].speed==10,"Original LS J overrides historical all-L execution policy");
        require(parsed[1].cnt==25 && parsed[2].fine && parsed[0].target==parsed[2].target,"Ordered repeated P instructions preserve independent speed and termination");
        record["points"]=QJsonArray{target("L",500,"mm/sec","CNT101",1)};
        bool rejected=false;try{readProgramTrajectoryMoves(record,Eigen::Isometry3d::Identity());}catch(...){rejected=true;}
        require(rejected,"Out-of-range CNT is rejected");
        std::vector<ProgramDemoMove> moves(3);
        moves[0].pose.translation()=Eigen::Vector3d(0,0,0);
        moves[1].pose.translation()=Eigen::Vector3d(.2,0,0);
        moves[2].pose.translation()=Eigen::Vector3d(.2,.2,0);
        for(auto& move:moves){move.speed=500;move.fine=false;move.cnt=100;}
        std::size_t corners=0;
        const auto blended=ProgramDemoTrajectory::sample(moves,30,corners);
        double nearest=1e10;
        for(const auto& sample:blended)nearest=std::min(nearest,(sample.point.tcpPose.translation()-moves[1].pose.translation()).norm());
        require(corners==1 && nearest>1e-5,"CNT100 actually rounds a corner using the empirical reference scale");
        require(blended.back().point.tcpPose.matrix().isApprox(moves.back().pose.matrix(),1e-12),"A final CNT move still reaches its final target");
        moves[1].fine=true;
        const auto fine=ProgramDemoTrajectory::sample(moves,30,corners);
        nearest=1e10;for(const auto& sample:fine)nearest=std::min(nearest,(sample.point.tcpPose.translation()-moves[1].pose.translation()).norm());
        require(corners==0 && nearest<1e-12,"FINE passes through the exact programmed corner");
        moves[1].fine=false;moves[1].cnt=0;
        const auto zero=ProgramDemoTrajectory::sample(moves,30,corners);
        nearest=1e10;for(const auto& sample:zero)nearest=std::min(nearest,(sample.point.tcpPose.translation()-moves[1].pose.translation()).norm());
        require(corners==0 && nearest<1e-12,"CNT0 retains the unrounded corner");
        moves[1].cnt=100;moves[2].motion='J';moves[2].speed=10;
        const auto joint=ProgramDemoTrajectory::sample(moves,30,corners);
        require(corners==0 && joint.back().jointArrival,"J boundary remains a joint arrival without applying an L blend radius");
        moves[2].motion='L';moves[2].speed=500;
        moves[1].pose.translation()=Eigen::Vector3d(1e-6,0,0);
        moves[2].pose.translation()=Eigen::Vector3d(1e-6,1e-6,0);
        const auto shortPath=ProgramDemoTrajectory::sample(moves,60,corners);
        require(!shortPath.empty() && shortPath.back().point.tcpPose.matrix().isApprox(moves.back().pose.matrix(),1e-12),"Short segments keep bounded trims and reach the final target");
        moves.resize(2);moves[1].pose.translation()=moves[0].pose.translation();
        moves[1].pose.linear()=Eigen::AngleAxisd(.5,Eigen::Vector3d::UnitZ()).toRotationMatrix();
        const auto rotate=ProgramDemoTrajectory::sample(moves,30,corners);
        require(rotate.size()>2 && rotate.back().point.time>0 && rotate.back().point.tcpPose.matrix().isApprox(moves.back().pose.matrix(),1e-12),"A repeated position with changed orientation is retained");
        bool cancelled=false;try{ProgramDemoTrajectory::sample(moves,30,corners,[]{return true;});}catch(...){cancelled=true;}
        require(cancelled,"STOP cancels geometry construction");

        std::vector<ProgramDemoMove> fanuc(2);
        fanuc[1].pose.translation().x() = 0.751;
        fanuc[1].speed = 500;
        const double rawTime = 1.504; // 188 ITP ticks.
        const double expectedSpeed = 0.751 / rawTime;
        for(int fps : {30,60,125,256}) {
            const auto samples = ProgramDemoTrajectory::sample(fanuc,fps,corners,{},nullptr,{},
                ProgramDemoInterpolation::Linear,ProgramDemoTiming::Fanuc8ms);
            require(std::abs(samples.back().point.time - (rawTime + 0.584)) < 1e-10,
                "FANUC applies 8 ms ITP quantization and 584 ms filter independently of display cadence");
            robottrajectory::JointTrajectory path;
            for(const auto& sample : samples)
                path.points.push_back({sample.point.time,{sample.point.tcpPose.translation().x()}});
            const auto profile = ProgramDemoTrajectory::tcpKinematics(path,[](const auto& q) {
                auto tcp = Eigen::Isometry3d::Identity();
                tcp.translation().x() = q.front();
                return tcp;
            });
            bool acceleration = false, deceleration = false;
            for(std::size_t i = 1; i < profile.size(); ++i) {
                if(std::abs(profile[i].time - i * .004) > 1e-10)
                    throw std::runtime_error("FANUC predicted samples must stay on the 4 ms grid");
                acceleration |= profile[i].acceleration > 1.;
                deceleration |= profile[i].acceleration < -1.;
            }
            require(acceleration && deceleration && std::abs(profile[200].speed - expectedSpeed) < 1e-10,
                "TCP plot contains acceleration, quantized cruise speed and deceleration");
        }
        fanuc.resize(3,fanuc.back());
        fanuc[1].fine=false;
        fanuc[1].cnt=100;
        fanuc[2].pose.translation().y()=0.5;
        const auto cnt=ProgramDemoTrajectory::sample(fanuc,125,corners,{},nullptr,{},
            ProgramDemoInterpolation::LocalBezierCnt,ProgramDemoTiming::Fanuc8ms);
        require(corners==1 && std::none_of(cnt.begin(),cnt.end(),[&](const auto& sample) {
            return (sample.point.tcpPose.translation()-fanuc[1].pose.translation()).norm()<1e-8;
        }),"FANUC CNT rounds a corner with the 3D displacement filter");
        const auto straight=ProgramDemoTrajectory::sample(fanuc,125,corners,{},nullptr,{},
            ProgramDemoInterpolation::Linear,ProgramDemoTiming::Fanuc8ms);
        require(corners==0 && std::any_of(straight.begin(),straight.end(),[&](const auto& sample) {
            return (sample.point.tcpPose.translation()-fanuc[1].pose.translation()).norm()<1e-10;
        }),"FANUC straight mode stops at the programmed corner");

        fanuc[1].fine = true;
        const auto filtered = ProgramDemoTrajectory::sample(fanuc, 125, corners, {}, nullptr, {},
            ProgramDemoInterpolation::LocalBezierCnt, ProgramDemoTiming::FanucCntV2);
        const double expectedDuration = (188 + 125 + 72 + 71) * 0.008;
        require(corners == 0 && std::abs(filtered.back().point.time - expectedDuration) < 1e-10
            && filtered.back().point.tcpPose.matrix().isApprox(fanuc.back().pose.matrix(), 1e-12),
            "CNTv2 demonstration keeps the FINE gap and reaches the endpoint on its 4 ms grid");

        CartesianMultiIkResult ik;ik.success=true;ik.source.jointNames={"a","b","c","d","e","f"};
        ik.source.cartesianControlPoints.points.resize(2);ik.layers.resize(2);
        ik.layers[0].pointIndex=0;ik.layers[0].time=0;ik.layers[0].candidates={candidate(.1),candidate(-1)};
        ik.layers[1].pointIndex=1;ik.layers[1].time=1;ik.layers[1].candidates={candidate(-3)};
        auto selected=ProgramDemoTrajectory::select(ik,std::vector<double>(6,0));
        require(selected.trajectory.points[0].q[0]==-1,"Global candidate selection avoids the greedy first-point trap");
        require(selected.trajectory.points[1].q[0]==-3,"A jump over 90 degrees is ranked, not rejected by an implicit gate");
        ik.layers[0].candidates={candidate(6.0),candidate(0)};ik.layers[1].candidates={candidate(6.1)};
        auto start=std::vector<double>(6,0);start[0]=6;
        selected=ProgramDemoTrajectory::select(ik,start);
        require(selected.trajectory.points[0].q[0]==6,"Real winding angles and current pose participate in selection");
        ik.layers[1].candidates.clear();rejected=false;
        try{ProgramDemoTrajectory::select(ik,start);}catch(...){rejected=true;}
        require(rejected,"An unsolved target cannot be skipped during selection");
        CartesianMultiIkOptions options;options.model.jointNames=ik.source.jointNames;
        options.model.seedJoints={1,0,0,0,0,0};options.lower=std::vector<double>(6,-3.14);options.upper=std::vector<double>(6,3.14);
        options.model.worldForwardKinematics=[](const std::vector<double>& q){
            auto p=Eigen::Isometry3d::Identity();p.translation()=Eigen::Vector3d(std::cos(q[0]),q[1],q[2]);
            p.linear()=(Eigen::AngleAxisd(q[3],Eigen::Vector3d::UnitX())*Eigen::AngleAxisd(q[4],Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(q[5],Eigen::Vector3d::UnitZ())).toRotationMatrix();return p;};
        auto plan=ik.source;for(auto& p:plan.cartesianControlPoints.points)p.tcpPose=options.model.worldForwardKinematics(options.model.seedJoints);
        options.preferredJoints={{1,0,0,0,0,0},{1,0,0,0,0,0}};options.expandEveryPoint=true;options.seedCount=16;
        const auto roots=ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(plan,options);
        require(roots.success && roots.layers[1].candidates.size()>1,"Successful continuation does not suppress alternate numerical IK roots");
        options.cachedCandidatesOnly=true;
        for(const auto& layer:roots.layers) {
            std::vector<std::vector<double>> row;
            for(const auto& c:layer.candidates)row.push_back(c.joints);
            options.devicePoseCandidates.push_back(row);
        }
        options.deviceSeedSolver=[](const auto&,const auto&,int)->std::vector<std::vector<double>> {
            throw std::runtime_error("Precomputed GPU roots must not invoke sequential seed solves");
        };
        const auto independent=ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(plan,options);
        require(independent.success && independent.layers[1].candidates.size()>1 && independent.layers[1].seedAttempts==0,
            "Independent GPU proposals retain multiple branches without predecessor or CPU numerical solving");
        options.devicePoseCandidates.pop_back();
        require(!ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(plan,options).success,
            "An incomplete independent GPU batch cannot silently fall back to CPU solving");
        options.cachedCandidatesOnly=false;
        options.cancelled=[]{return true;};
        require(ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(plan,options).cancelled,"STOP cancels numerical branch enumeration");
        return 0;
    } catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}
