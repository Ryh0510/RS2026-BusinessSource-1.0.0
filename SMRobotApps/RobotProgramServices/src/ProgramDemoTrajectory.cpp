#include <NativePlanning/ProjectMotionPlanning/ProgramDemoTrajectory.h>
#include <NativePlanning/ProjectMotionPlanning/CalibratedCntPath.h>
#include <NativePlanning/ProjectMotionPlanning/GeometricCntPath.h>

#include <NativePlanning/MotionPlanningCore/CntTrajectorySurrogate.h>
#include <NativePlanning/MotionPlanningCore/ModelJointCoupling.h>
#include <NativePlanning/ProjectMotionPlanning/LayeredIkGraph.h>
#include <NativePlanning/ProjectMotionPlanning/ModelChainKinematics.h>
#include <NativePlanning/ProjectMotionPlanning/CudaTrajectoryInverseKinematics.h>
#include <SprayTrajectoryCore/FanucKinematics/FanucTrajectoryInterpolator.h>
#include "CudaSeedSolver.h"
#include <RobotIO/IRobotLoader.h>
#include <SimulationProject/AssetResolver.h>
#include <SimulationProject/ProjectDocument.h>
#include <QJsonArray>
#include <QRegularExpression>
#include <QtGlobal>

#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <limits>
#include <memory>
#include <stdexcept>

namespace rws_native_program {
namespace {
constexpr double pi = 3.14159265358979323846;
constexpr std::size_t sampleBudget = 500000;

void checkCancel(const std::function<bool()>& cancelled) {
    if(cancelled && cancelled()) throw std::runtime_error("Program preparation cancelled");
}

bool validFrameRate(int rate) {
    return rate == 30 || rate == 60 || rate == 125 || rate == 256;
}

void appendTcpKinematics(std::vector<ProgramDemoTcpKinematics>& profile,
    double time, const Eigen::Vector3d& position, Eigen::Vector3d& previous) {
    if(!position.allFinite() || !std::isfinite(time))
        throw std::runtime_error("Invalid TCP profile sample");
    if(profile.empty()) {
        profile.push_back({time, 0.0, 0.0, position});
    } else {
        const double dt = time - profile.back().time;
        if(dt <= 0) throw std::runtime_error("TCP profile time must increase");
        const double speed = (position - previous).norm() / dt;
        profile.push_back({time, speed, (speed - profile.back().speed) / dt, position});
    }
    previous = position;
}

std::vector<ProgramDemoSample> sampleFanuc(const std::vector<ProgramDemoMove>& moves,
    bool linear, std::size_t& blendedCorners, const std::function<bool()>& cancelled, bool cntV2) {
    using namespace spraytrajectory;
    constexpr double step = FanucKinematicProfile::sampleSeconds;
    std::vector<ProgramDemoSample> output(1);
    output.front().point.tcpPose = moves.front().pose;
    output.front().jointArrival = moves.front().motion == 'J';
    blendedCorners = 0;
    for(std::size_t start = 0; start + 1 < moves.size();) {
        checkCancel(cancelled);
        std::size_t end = start + 1;
        if(moves[end].motion == 'J') {
            ProgramDemoSample target;
            target.point.tcpPose = moves[end].pose;
            target.point.time = output.back().point.time + step;
            target.move = end;
            target.jointArrival = true;
            output.push_back(std::move(target));
            start = end;
            continue;
        }
        while(end + 1 < moves.size() && moves[end + 1].motion == 'L') {
            const bool stop = moves[end].fine || moves[end].cnt <= 0;
            if(stop && !cntV2) break;
            const Eigen::Vector3d into = moves[end].pose.translation() - moves[end - 1].pose.translation();
            const Eigen::Vector3d out = moves[end + 1].pose.translation() - moves[end].pose.translation();
            const bool hasCorner = into.norm() > 1e-10 && out.norm() > 1e-10
                && (into.normalized() - out.normalized()).norm() > 1e-6;
            if(linear && hasCorner) break;
            if(hasCorner && !stop) ++blendedCorners;
            ++end;
        }

        SprayTrajectory path;
        auto& points = path.segments.emplace_back().points;
        points.reserve(end - start + 1);
        for(std::size_t i = start; i <= end; ++i) {
            const auto& move = moves[i];
            SprayPathPoint point;
            point.tcpPose = move.pose;
            point.velocity = move.speed * 0.001;
            point.cntValue = int(std::lround(move.cnt));
            point.isFineTermination = move.fine;
            point.accPercent = move.accPercent;
            point.workpieceRegionId = int(std::min(i + 1, end));
            if(i != start) {
                const auto angle = Eigen::Quaterniond(moves[i - 1].pose.linear())
                    .angularDistance(Eigen::Quaterniond(move.pose.linear()));
                point.time = points.back().time + std::max(step, angle / (pi / 2));
            }
            points.push_back(std::move(point));
        }
        const auto filtered = cntV2 ? interpolateFanucCntV2(path, {}, cancelled)
                                    : interpolateFanucTrajectory4ms(path);
        if(filtered.size() - 1 > sampleBudget - output.size())
            throw std::runtime_error("Program sample budget exceeded");
        const double startTime = output.back().point.time;
        for(std::size_t i = 1; i < filtered.size(); ++i) {
            checkCancel(cancelled);
            ProgramDemoSample sample;
            sample.point.time = startTime + filtered[i].time;
            sample.point.tcpPose = filtered[i].tcpPose;
            sample.move = std::size_t(filtered[i].workpieceRegionId);
            output.push_back(std::move(sample));
        }
        start = end;
    }
    return output;
}

Eigen::Isometry3d pose(const simulation_project::TransformDesc& d) {
    Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
    t.translation() = Eigen::Vector3d(d.x,d.y,d.z);
    t.linear() = (Eigen::AngleAxisd(d.yaw,Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(d.pitch,Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(d.roll,Eigen::Vector3d::UnitX())).toRotationMatrix();
    return t;
}

Eigen::Isometry3d interpolate(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b, double u) {
    Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
    result.translation() = (1-u)*a.translation()+u*b.translation();
    result.linear() = Eigen::Quaterniond(a.rotation()).slerp(u,Eigen::Quaterniond(b.rotation())).toRotationMatrix();
    return result;
}

// Extract a setback scale from the latest FIXED-path empirical function. This is
// only a local visual approximation on other programs, not a general FANUC model.
double referenceSetback(double speed, double cnt) {
    if(cnt<=0) return 0;
    const double referenceSpeed = std::clamp(speed,100.0,2000.0);
    const auto path = rws_native_planning::CntTrajectorySurrogate::sample(referenceSpeed,cnt,501);
    const auto baseline = rws_native_planning::CntTrajectorySurrogate::sample(referenceSpeed,0,501);
    const Eigen::Vector3d centre(1394.7999267578125,1358.1983642578125,360.7569274902344);
    const std::array<Eigen::Vector3d,8> controls{{{0,0,0},{-100,-60,0},{100,-60,0},
        {-100,0,0},{100,0,0},{-100,60,0},{100,60,0},{0,0,0}}};
    std::vector<double> setbacks;
    for(std::size_t c=1;c+1<controls.size();++c) {
        const Eigen::Vector3d corner = centre+controls[c];
        double distance=1e100, zero=1e100;
        for(std::size_t i=0;i<path.size();++i) {
            distance=std::min(distance,(Eigen::Vector3d(path[i].worldMm.data())-corner).norm());
            zero=std::min(zero,(Eigen::Vector3d(baseline[i].worldMm.data())-corner).norm());
        }
        const auto incoming=(controls[c]-controls[c-1]).normalized().eval();
        const auto outgoing=(controls[c+1]-controls[c]).normalized().eval();
        const double turn=(outgoing-incoming).norm();
        if(turn>1e-6) setbacks.push_back(4*std::max(0.0,distance-zero)/turn*.001);
    }
    std::sort(setbacks.begin(),setbacks.end());
    return setbacks.empty()?0:setbacks[setbacks.size()/2];
}

rws_native_planning::CartesianIkOptions fastModel(const simulation_project::ProjectDocument& document,
    const std::filesystem::path& basePath, const std::string& robotId,
    const std::vector<std::string>& names, const std::vector<double>& start,
    const std::function<Eigen::Isometry3d(const std::vector<double>&)>& actualFk,
    std::vector<double>& jointSpeeds, std::shared_ptr<rws_native_planning::ModelChainKinematics>& chainSnapshot) {
    rws_native_planning::CartesianIkOptions result;
    result.robotId=robotId;result.jointNames=names;result.seedJoints=start;
    result.worldForwardKinematics=actualFk;
    jointSpeeds.assign(6,pi);
    const auto found=std::find_if(document.robots.begin(),document.robots.end(),
        [&](const auto& robot){return robot.id==robotId;});
    if(found==document.robots.end()) throw std::runtime_error("Robot no longer exists");
    if(found->sourceType!="urdf") return result;
    const auto context=simulation_project::AssetResolver::makeProjectContext(basePath,document);
    const auto path=simulation_project::AssetResolver::resolveProjectPath(context,found->sourcePath);
    auto models=IRobotLoader::get_robots(RobotType::URDFRobot,path.u8string());
    if(found->sourceModelIndex<0 || std::size_t(found->sourceModelIndex)>=models.size())
        throw std::runtime_error("Cannot load actual robot for program IK");
    auto& model=models[found->sourceModelIndex];
    const auto coupling=rws_native_planning::ModelJointCoupling::load(model,path);
    robotinstance::RobotInstance instance(model);
    instance.setBaseTransform(pose(found->baseTransform));
    for(std::size_t i=0;i<names.size();++i) {
        const auto& joint=model.joints.at(model.jointNameToIndex.at(names[i]));
        instance.setJoint(std::size_t(joint.dofIndex),start[i]);
        // If velocity metadata is absent, pi rad/s remains an explicit preview estimate.
        if(joint.hasVelocityLimit && std::isfinite(joint.maxVelocity) && joint.maxVelocity>0)
            jointSpeeds[i]=joint.maxVelocity;
    }
    rws_native_planning::ModelJointCoupling::update(instance);
    const auto link=model.links.count("ee_link")?std::string("ee_link"):
        model.joints.at(model.jointNameToIndex.at(names.back())).child;
    const Eigen::Isometry3d linkFromTcp=instance.getLinkTransform(link).inverse()*actualFk(start);
    auto chain=std::make_shared<rws_native_planning::ModelChainKinematics>(instance,names,link,linkFromTcp);
    for(int test=0;test<3;++test) {
        auto q=start;
        for(std::size_t j=0;j<q.size();++j)q[j]+=(test-1)*.027*(j+1);
        if(!chain->forward(q).matrix().isApprox(actualFk(q).matrix(),1e-7))
            throw std::runtime_error("Program IK chain differs from current robot/TCP");
    }
    result.worldForwardKinematics=[chain](const auto& q){return chain->forward(q);};
    result.worldGeometricJacobian=[chain](const auto& q,const auto& tcp,auto& jacobian){return chain->jacobian(q,tcp,jacobian);};
    chainSnapshot=chain;
    return result;
}
}

std::vector<ProgramDemoSample> ProgramDemoTrajectory::sample(const std::vector<ProgramDemoMove>& moves,
    int frameRate,std::size_t& blendedCorners,const std::function<bool()>& cancelled,
    ProgramDemoCalibration* calibration,
    const std::function<Eigen::Isometry3d(const std::vector<double>&)>& actualFk,
    ProgramDemoInterpolation interpolation, ProgramDemoTiming timing) {
    if(moves.empty() || !validFrameRate(frameRate))throw std::runtime_error("Invalid program/frame rate");
    if(timing != ProgramDemoTiming::Legacy) {
        if(calibration) *calibration = {};
        return sampleFanuc(moves, interpolation == ProgramDemoInterpolation::Linear,
            blendedCorners, cancelled, timing == ProgramDemoTiming::FanucCntV2);
    }
    if(interpolation==ProgramDemoInterpolation::GeometricCnt)
        return GeometricCntPath::sample(moves,frameRate,blendedCorners,calibration,cancelled);
    if(calibration)*calibration={};
    std::vector<double> trim(moves.size(),0);
    std::vector<std::pair<std::pair<double,double>,double>> referenceCache;
    blendedCorners=0;
    for(std::size_t i=1;i+1<moves.size();++i) {
        checkCancel(cancelled);
        if(interpolation==ProgramDemoInterpolation::Linear)continue;
        if(moves[i].motion!='L' || moves[i+1].motion!='L' || moves[i].fine ||
            (moves[i].cnt<=0 && !(calibration && interpolation==ProgramDemoInterpolation::LocalBezierCnt)))continue;
        const auto in=(moves[i].pose.translation()-moves[i-1].pose.translation()).eval();
        const auto out=(moves[i+1].pose.translation()-moves[i].pose.translation()).eval();
        if(in.norm()<1e-8 || out.norm()<1e-8)continue;
        const double turn=(out.normalized()-in.normalized()).norm();
        if(turn<1e-4 || turn>1.9999)continue;
        const auto key=std::make_pair(moves[i].speed,moves[i].cnt);
        auto cached=std::find_if(referenceCache.begin(),referenceCache.end(),[&](const auto& v){return v.first==key;});
        if(cached==referenceCache.end()) {
            referenceCache.push_back({key,referenceSetback(key.first,key.second)});cached=referenceCache.end()-1;
        }
        trim[i]=std::min({cached->second*turn/std::sqrt(2.0),.45*in.norm(),.45*out.norm()});
        if(calibration && interpolation==ProgramDemoInterpolation::LocalBezierCnt) {
            const double requested=cached->second*turn/std::sqrt(2.0);
            const double limit=.45*std::min(in.norm(),out.norm());
            calibration->localCorners.push_back({i,cached->second,turn,requested,limit,trim[i],requested>limit});
            if(moves[i].cnt>0 && (moves[i].speed<100 || moves[i].speed>2000))++calibration->referenceSpeedClamped;
        }
        if(trim[i]>1e-8)++blendedCorners;
    }
    std::vector<ProgramDemoSample> samples;
    ProgramDemoSample first;first.point.tcpPose=moves.front().pose;first.jointArrival=moves.front().motion=='J';samples.push_back(first);
    double time=0;
    const auto append=[&](const std::function<Eigen::Isometry3d(double)>& evaluate,
                          double speed,std::size_t move,bool stopStart,bool stopEnd) {
        // Arc lookup ensures time and orientation advance together on a corner curve.
        std::array<double,33> length{};
        auto previous=evaluate(0);
        double angle=0;
        for(int i=1;i<=32;++i) {
            const auto current=evaluate(double(i)/32);
            length[i]=length[i-1]+(current.translation()-previous.translation()).norm();
            angle+=Eigen::Quaterniond(previous.rotation()).angularDistance(Eigen::Quaterniond(current.rotation()));previous=current;
        }
        const double extent=length.back();
        if(extent<1e-10 && angle<1e-10)return;
        const double factor=stopStart && stopEnd?1.5:(stopStart || stopEnd?4.0/3.0:1.0);
        const double duration=std::max({1.0/frameRate,extent/std::max(1e-6,speed*.001)*factor,angle/(pi/2)*factor});
        const double countValue=std::max({1.0,std::ceil(duration*frameRate),std::ceil(extent/.005),std::ceil(angle/(pi/180))});
        if(countValue>sampleBudget || samples.size()+std::size_t(countValue)>sampleBudget)throw std::runtime_error("Program sample budget exceeded");
        const auto count=std::size_t(countValue);
        for(std::size_t n=1;n<=count;++n) {
            checkCancel(cancelled);
            const double t=double(n)/count;
            const double f=stopStart && stopEnd?t*t*(3-2*t):stopStart?t*t*(2-t):stopEnd?t+t*t-t*t*t:t;
            double u=f;
            if(extent>1e-10) {
                const auto it=std::lower_bound(length.begin()+1,length.end(),f*extent);
                const auto k=std::min<std::size_t>(31,std::size_t(it-length.begin()-1));
                u=(k+(f*extent-length[k])/std::max(1e-15,length[k+1]-length[k]))/32;
            }
            ProgramDemoSample sample;sample.move=move;sample.point.time=time+t*duration;
            sample.point.tcpPose=evaluate(std::clamp(u,0.0,1.0));samples.push_back(std::move(sample));
        }
        time+=duration;
    };
    for(std::size_t i=1;i<moves.size();++i) {
        checkCancel(cancelled);
        if(moves[i].motion=='J') {
            ProgramDemoSample sample;sample.move=i;sample.jointArrival=true;sample.point.tcpPose=moves[i].pose;
            sample.point.time=(time+=1.0/frameRate);samples.push_back(std::move(sample));continue;
        }
        const double distance=(moves[i].pose.translation()-moves[i-1].pose.translation()).norm();
        const auto start=trim[i-1]>0?interpolate(moves[i-1].pose,moves[i].pose,
            trim[i-1]/std::max(distance,1e-15)):moves[i-1].pose;
        const auto end=trim[i]>0 && distance>0?interpolate(moves[i-1].pose,moves[i].pose,1-trim[i]/distance):moves[i].pose;
        const bool stopStart=i==1 || moves[i-1].fine || moves[i-1].motion=='J';
        const bool stopEnd=trim[i]<=0 && (moves[i].fine || i+1==moves.size() || moves[i+1].motion=='J');
        append([start,end](double u){return interpolate(start,end,u);},moves[i].speed,i,stopStart,stopEnd);
        if(trim[i]>0) {
            const double after=(moves[i+1].pose.translation()-moves[i].pose.translation()).norm();
            const auto exit=interpolate(moves[i].pose,moves[i+1].pose,trim[i]/after);
            const auto corner=moves[i].pose;
            append([end,corner,exit](double u){return interpolate(interpolate(end,corner,u),interpolate(corner,exit,u),u);},
                std::min(moves[i].speed,moves[i+1].speed),i,false,false);
        }
    }
    // Duplicate controls may have been collapsed; always retain the final pose.
    if((samples.back().point.tcpPose.matrix()-moves.back().pose.matrix()).norm()>1e-9)
        throw std::runtime_error("Program sampler did not reach its final target");
    // LocalBezierCnt deliberately stops here: neither the four-point model
    // nor the historical fixed-window V3 overlay participates in this mode.
    // Preserve the legacy overlay only for existing non-CNT callers.
    if(calibration) {
        if(interpolation==ProgramDemoInterpolation::Legacy)
            CalibratedCntPath::apply(moves,samples,*calibration,cancelled,actualFk);
    }
    return samples;
}

rws_native_planning::StoredMotionPlan ProgramDemoTrajectory::select(
    rws_native_planning::CartesianMultiIkResult candidates,const std::vector<double>& start,
    const std::function<bool()>& cancelled) {
    rws_native_planning::CartesianIkLayer initial;initial.time=-1;
    rws_native_planning::CartesianIkCandidate candidate;candidate.joints=start;
    for(double q:start)candidate.turns.push_back(int(std::floor((q+pi)/(2*pi))));
    initial.candidates.push_back(candidate);candidates.layers.insert(candidates.layers.begin(),initial);
    candidates.source.cartesianControlPoints.points.insert(candidates.source.cartesianControlPoints.points.begin(),robottrajectory::TimedCartesianPoint{});
    for(std::size_t i=0;i<candidates.layers.size();++i)candidates.layers[i].pointIndex=i;
    rws_native_planning::LayeredIkGraphOptions graph;graph.maxPaths=1;graph.cancelled=cancelled;
    const auto selected=rws_native_planning::ProjectLayeredIkGraph::filter(candidates,graph);
    if(!selected.success)throw std::runtime_error(selected.message);
    auto selections=selected.paths.front().selections;selections.erase(selections.begin());
    candidates.layers.erase(candidates.layers.begin());
    candidates.source.cartesianControlPoints.points.erase(candidates.source.cartesianControlPoints.points.begin());
    for(std::size_t i=0;i<candidates.layers.size();++i)candidates.layers[i].pointIndex=i;
    rws_native_planning::StoredMotionPlan output;std::string error;
    if(!rws_native_planning::ProjectTrajectoryInverseKinematics::selectMultiIkTrajectory(candidates,selections,output,error))throw std::runtime_error(error);
    return output;
}

rws_native_planning::CartesianMultiIkOptions ProgramDemoTrajectory::ikModel(
    const simulation_project::ProjectDocument& document,const std::filesystem::path& basePath,
    const std::string& robotId,const std::vector<std::string>& names,const std::vector<double>& start,
    const std::function<Eigen::Isometry3d(const std::vector<double>&)>& actualFk) {
    if(names.size()!=6 || start.size()!=6 || !actualFk)throw std::runtime_error("Placement search requires a six-axis TCP model");
    rws_native_planning::CartesianMultiIkOptions options;
    std::vector<double> speeds;
    std::shared_ptr<rws_native_planning::ModelChainKinematics> chain;
    options.model=fastModel(document,basePath,robotId,names,start,actualFk,speeds,chain);
    std::string error;
    if(!rws_native_planning::ProjectTrajectoryInverseKinematics::readRevoluteJointLimits(document,basePath,robotId,names,options.lower,options.upper,error))throw std::runtime_error(error);
    for(std::size_t j=0;j<6;++j) {
        if(!std::isfinite(options.lower[j]))options.lower[j]=start[j]-2*pi;
        if(!std::isfinite(options.upper[j]))options.upper[j]=start[j]+2*pi;
    }
    options.seedCount=24;options.maxIterations=100;options.maxCandidatesPerPoint=256;
    options.expandEveryPoint=true;options.positionTolerance=2e-6;options.orientationTolerance=2e-6;
    return options;
}

ProgramDemoResult ProgramDemoTrajectory::prepare(const simulation_project::ProjectDocument& document,
    const std::filesystem::path& basePath,const std::string& robotId,const std::vector<std::string>& names,
    const std::vector<ProgramDemoMove>& moves,const std::vector<double>& start,
    const std::function<Eigen::Isometry3d(const std::vector<double>&)>& actualFk,int frameRate,
    const std::function<bool()>& cancelled,const Progress& progress,const std::string& backendOverride,bool failFast,
    ProgramDemoInterpolation interpolation, ProgramDemoTiming timing) {
    if(names.size()!=6 || start.size()!=6 || !actualFk)throw std::runtime_error("Program demonstration requires a six-axis TCP model");
    checkCancel(cancelled);
    ProgramDemoResult output;
    if(progress)progress(0,0,moves.size());
    const auto samples=sample(moves,frameRate,output.blendedCorners,cancelled,&output.calibration,actualFk,interpolation,timing);
    rws_native_planning::StoredMotionPlan plan;plan.robotId=robotId;plan.jointNames=names;
    for(const auto& sample:samples)plan.cartesianControlPoints.points.push_back(sample.point);
    rws_native_planning::CartesianMultiIkOptions options;
    std::vector<double> jointSpeeds;
    std::shared_ptr<rws_native_planning::ModelChainKinematics> chain;
    options.model=fastModel(document,basePath,robotId,names,start,actualFk,jointSpeeds,chain);
    std::string error;
    if(!rws_native_planning::ProjectTrajectoryInverseKinematics::readRevoluteJointLimits(document,basePath,robotId,names,options.lower,options.upper,error))throw std::runtime_error(error);
    for(std::size_t j=0;j<6;++j) {
        if(!std::isfinite(options.lower[j]))options.lower[j]=start[j]-2*pi;
        if(!std::isfinite(options.upper[j]))options.upper[j]=start[j]+2*pi;
    }
    options.seedCount=24;options.maxIterations=100;options.maxCandidatesPerPoint=256;
    options.expandEveryPoint=true;options.cancelled=cancelled;
    options.positionTolerance=2e-6;options.orientationTolerance=2e-6;
    options.progress=[&](std::size_t n,std::size_t total){if(progress)progress(1,n,total);};
    const auto ikStarted=std::chrono::steady_clock::now();
    const auto backend=backendOverride.empty()?qEnvironmentVariable("RWS_PROGRAM_DEMO_IK","auto"):QString::fromStdString(backendOverride);
    if(backend!="auto" && backend!="cuda" && backend!="cpu")throw std::runtime_error("Unknown program IK backend");
    if(timing != ProgramDemoTiming::Legacy && backend == "cpu")
        throw std::runtime_error("FANUC demonstration requires CUDA IK");
    if(backend!="cpu") {
        try {
            if(!chain)throw std::runtime_error("Actual robot chain does not support CUDA IK");
            if(progress)progress(5,0,samples.size());
            options.deviceSeedSolver=rws_native_planning::cudaTrajectorySeedSolver(*chain,options);
            const auto seedCapacity=rws_native_planning::detail::CudaSeedSolver::batchSeedCapacity();
            options.devicePoseCandidates.resize(samples.size());
            std::vector<Eigen::Matrix4d> goals;
            std::vector<std::vector<double>> seeds;
            std::vector<std::size_t> owners;
            const auto flush=[&]() {
                checkCancel(cancelled);
                auto roots=options.deviceSeedSolver(goals,seeds,options.maxIterations);
                if(roots.size()!=seeds.size())throw std::runtime_error("CUDA IK batch output shape mismatch");
                ++output.gpuBatches;output.gpuSeedCount+=seeds.size();
                output.maxGpuBatchSeedCount=std::max(output.maxGpuBatchSeedCount,seeds.size());
                for(std::size_t k=0;k<roots.size();++k)if(roots[k].size()==6) {
                    auto& row=options.devicePoseCandidates[owners[k]];
                    if(!std::any_of(row.begin(),row.end(),[&](const auto& q){
                        for(std::size_t j=0;j<6;++j)if(std::abs(q[j]-roots[k][j])>options.duplicateTolerance)return false;
                        return true;
                    }))row.push_back(std::move(roots[k]));
                }
                if(progress)progress(3,owners.back()+1,samples.size());
                goals.clear();seeds.clear();owners.clear();
            };
            const int primes[]={2,3,5,7,11,13};
            // Independent multi-start roots across poses. No predecessor/continuity
            // solving here; the existing global graph chooses the final combination.
            for(std::size_t i=0;i<samples.size();++i)for(int n=0;n<=64;++n) {
                checkCancel(cancelled);
                auto q=start;
                if(n)for(std::size_t j=0;j<6;++j) {
                    int k=n;double r=0,f=1.0/primes[j];
                    while(k){r+=f*(k%primes[j]);k/=primes[j];f/=primes[j];}
                    q[j]=std::clamp(-pi+2*pi*r,options.lower[j],options.upper[j]);
                }
                goals.push_back(samples[i].point.tcpPose.matrix());seeds.push_back(q);owners.push_back(i);
                if(seeds.size()==seedCapacity)flush();
            }
            if(!seeds.empty())flush();
            options.cachedCandidatesOnly=true;
            options.progress=[&](std::size_t n,std::size_t total){if(progress)progress(4,n,total);};
            output.ikBackend="cuda";
        } catch(const std::exception& failure) {
            checkCancel(cancelled);
            if(backend=="cuda" || timing != ProgramDemoTiming::Legacy)throw;
            output.ikBackend="cpu_fallback";output.ikBackendDetail=failure.what();
            options.deviceSeedSolver={};options.devicePoseCandidates.clear();
            options.cachedCandidatesOnly=false;
            options.progress=[&](std::size_t n,std::size_t total){if(progress)progress(6,n,total);};
        }
    }
    if(failFast)options.layerReady=[&](const rws_native_planning::CartesianIkLayer& layer) {
        if(layer.candidates.empty())throw std::runtime_error("Program IK has no legal solution at P["+
            std::to_string(moves[samples.at(layer.pointIndex).move].target)+"], sample "+std::to_string(layer.pointIndex+1));
    };
    auto candidates=rws_native_planning::ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(plan,options);
    output.ikSeconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-ikStarted).count();
    checkCancel(cancelled);
    if(!candidates.success) {
        for(std::size_t i=0;i<candidates.layers.size();++i)if(candidates.layers[i].candidates.empty())
            throw std::runtime_error("Program IK has no legal solution at P["+std::to_string(moves[samples[i].move].target)+"], sample "+std::to_string(i+1)+": "+candidates.layers[i].message);
        throw std::runtime_error(candidates.message);
    }
    for(const auto& layer:candidates.layers){output.candidateCount+=layer.candidates.size();output.truncatedLayers+=layer.truncated?1:0;}
    if(progress)progress(2,0,samples.size());
    auto chosen=select(std::move(candidates),start,cancelled);
    double time=0;
    auto previous=start;
    // Every program starts at the displayed joints, including the initial J move.
    output.trajectory.points.push_back({0,start});
    const bool fanuc = timing != ProgramDemoTiming::Legacy;
    Eigen::Vector3d previousTcp = Eigen::Vector3d::Zero();
    if(fanuc) {
        output.tcpKinematics.reserve(samples.size());
        appendTcpKinematics(output.tcpKinematics,0,actualFk(start).translation(),previousTcp);
    }
    for(std::size_t i=0;i<samples.size();++i) {
        checkCancel(cancelled);
        auto point=chosen.trajectory.points[i];
        const auto tcp=actualFk(point.q);
        output.maxPositionError=std::max(output.maxPositionError,(tcp.translation()-samples[i].point.tcpPose.translation()).norm());
        output.maxOrientationError=std::max(output.maxOrientationError,Eigen::Quaterniond(tcp.rotation()).angularDistance(Eigen::Quaterniond(samples[i].point.tcpPose.rotation())));
        for(std::size_t j=0;j<6;++j)output.maxJointDelta=std::max(output.maxJointDelta,std::abs(point.q[j]-previous[j]));
        if(samples[i].jointArrival || i==0) {
            const auto& move=moves[samples[i].move];
            const double step=fanuc
                ? spraytrajectory::FanucKinematicProfile::sampleSeconds : 1.0/frameRate;
            double duration=step;
            const double fraction=move.motion=='J'?move.speed/100:.1;
            for(std::size_t j=0;j<6;++j)duration=std::max(duration,std::abs(point.q[j]-previous[j])/(jointSpeeds[j]*fraction)*1.5);
            const auto count=std::size_t(std::ceil(duration/step));
            if(fanuc) duration=count*step;
            if(count>sampleBudget || output.trajectory.points.size()+count>sampleBudget)throw std::runtime_error("Joint entry sample budget exceeded");
            for(std::size_t n=1;n<=count;++n) {
                checkCancel(cancelled);
                const double t=double(n)/count, f=t*t*(3-2*t);
                robottrajectory::TimedJointPoint entry;entry.time=time+t*duration;entry.q.resize(6);
                for(std::size_t j=0;j<6;++j)entry.q[j]=(1-f)*previous[j]+f*point.q[j];
                if(fanuc) {
                    const Eigen::Vector3d predicted = n == count ? Eigen::Vector3d(samples[i].point.tcpPose.translation())
                        : Eigen::Vector3d(actualFk(entry.q).translation());
                    appendTcpKinematics(output.tcpKinematics,entry.time,predicted,previousTcp);
                }
                output.trajectory.points.push_back(std::move(entry));
            }
            time+=duration;
        } else {
            auto middle=previous;
            for(std::size_t j=0;j<6;++j) {
                output.maxLinearJointDelta=std::max(output.maxLinearJointDelta,std::abs(point.q[j]-previous[j]));
                middle[j]=(previous[j]+point.q[j])*.5;
            }
            // Verify the same joint interpolation the viewport uses between samples.
            // This is measured against the local pose chord, not controller ground truth.
            const auto expected=interpolate(samples[i-1].point.tcpPose,samples[i].point.tcpPose,.5);
            const auto actual=actualFk(middle);
            output.maxInterpolationPositionError=std::max(output.maxInterpolationPositionError,
                (actual.translation()-expected.translation()).norm());
            output.maxInterpolationOrientationError=std::max(output.maxInterpolationOrientationError,
                Eigen::Quaterniond(actual.rotation()).angularDistance(Eigen::Quaterniond(expected.rotation())));
            time+=samples[i].point.time-samples[i-1].point.time;
            point.time=time;
            if(fanuc)
                appendTcpKinematics(output.tcpKinematics,time,samples[i].point.tcpPose.translation(),previousTcp);
            output.trajectory.points.push_back(std::move(point));
        }
        previous=chosen.trajectory.points[i].q;
        if(progress && (i%64==0 || i+1==samples.size()))progress(2,i+1,samples.size());
    }
    if(output.maxPositionError>options.positionTolerance*1.01 || output.maxOrientationError>options.orientationTolerance*1.01)
        throw std::runtime_error("Selected program joints failed independent actual-model FK");
    return output;
}

std::vector<ProgramDemoTcpKinematics> ProgramDemoTrajectory::tcpKinematics(
    const robottrajectory::JointTrajectory& trajectory,
    const std::function<Eigen::Isometry3d(const std::vector<double>&)>& actualFk,
    const std::function<bool()>& cancelled) {
    std::vector<ProgramDemoTcpKinematics> result;
    result.reserve(trajectory.points.size());
    Eigen::Vector3d previous = Eigen::Vector3d::Zero();
    for(const auto& point : trajectory.points) {
        checkCancel(cancelled);
        appendTcpKinematics(result,point.time,actualFk(point.q).translation(),previous);
    }
    return result;
}
}
