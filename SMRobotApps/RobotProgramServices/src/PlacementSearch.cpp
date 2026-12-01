#include <NativePlanning/ProjectMotionPlanning/PlacementSearch.h>
#include <Eigen/SVD>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <tuple>

namespace rws_native_program {
namespace {
constexpr double pi=3.14159265358979323846;
double halton(int n,int base) {
    double r=0,f=1.0/base;
    for(;n;n/=base,f/=base) r+=f*(n%base);
    return r;
}
bool stopped(const PlacementSearch::Cancelled& c) { return c && c(); }
bool better(const PlacementCandidate& a,const PlacementCandidate& b) {
    const auto key=[](const PlacementCandidate& c) {
        const auto& e=c.evaluation;
        return std::make_tuple(!e.fullPath,-e.coverage,
            std::floor(e.maxJointStep/.03),
            -std::floor(e.minimumLimitMargin/.02),
            e.fullPath?-std::floor(e.minimumJacobianSigma/.01):0,
            std::floor(c.verticalError/1e-6),c.referenceDistance);
    };
    return key(a)<key(b);
}
std::vector<ProgramDemoMove> placed(const PlacementSearchRequest& request,const Eigen::Isometry3d& frame) {
    auto moves=request.localMoves;
    for(auto& m:moves)m.pose=frame*m.pose;
    return moves;
}
std::vector<std::size_t> indices(std::size_t count,std::size_t budget) {
    std::vector<std::size_t> out;
    if(!count)return out;
    const auto n=std::min(count,budget);
    for(std::size_t i=0;i<n;++i)out.push_back(n==1?0:i*(count-1)/(n-1));
    return out;
}
void limits(PlacementEvaluation& e,const robottrajectory::JointTrajectory& trajectory,
    const std::vector<double>& lower,const std::vector<double>& upper) {
    e.minimumLimitMargin=1;
    for(const auto& p:trajectory.points)for(std::size_t j=0;j<p.q.size();++j) {
        const double width=upper[j]-lower[j];
        if(width>1e-10)e.minimumLimitMargin=std::min(e.minimumLimitMargin,
            std::min(p.q[j]-lower[j],upper[j]-p.q[j])/width);
    }
}
}

double PlacementSearch::verticalError(const Eigen::Isometry3d& frame,const PlacementSearchOptions& o) {
    if(o.verticalAxis<0)return 0;
    double d=frame.linear().col(o.verticalAxis).dot(Eigen::Vector3d::UnitZ());
    if(o.verticalDirection==1)d=-d;
    if(o.verticalDirection==2)d=std::abs(d);
    return std::acos(std::clamp(d,-1.0,1.0));
}

std::vector<Eigen::Isometry3d> PlacementSearch::frames(const PlacementSearchOptions& o) {
    if(!o.reference.matrix().allFinite() || !o.minimumOffset.allFinite() || !o.maximumOffset.allFinite() ||
       (o.minimumOffset.array()>o.maximumOffset.array()).any() || o.verticalAxis < -1 || o.verticalAxis>2 ||
       o.verticalDirection<0 || o.verticalDirection>2 || o.candidateBudget<1 || o.candidateBudget>2000)
        throw std::runtime_error("Invalid placement search bounds or preference");
    std::vector<Eigen::Matrix3d> rotations;
    if(!o.rotate) rotations.push_back(o.reference.linear());
    else {
        for(int sign:{1,-1}) {
            if(o.verticalAxis<0 && sign<0)continue;
            if(o.verticalAxis>=0 && o.verticalDirection!=2 && sign!=(o.verticalDirection==0?1:-1))continue;
            Eigen::Matrix3d aligned=o.reference.linear();
            if(o.verticalAxis>=0)aligned=Eigen::Quaterniond::FromTwoVectors(
                o.reference.linear().col(o.verticalAxis),sign*Eigen::Vector3d::UnitZ()).toRotationMatrix()*aligned;
            for(int yaw=0;yaw<4;++yaw)rotations.push_back(Eigen::AngleAxisd(yaw*pi/2,Eigen::Vector3d::UnitZ()).toRotationMatrix()*aligned);
        }
    }
    std::vector<Eigen::Isometry3d> out;
    const auto append=[&](const Eigen::Vector3d& delta,const Eigen::Matrix3d& rotation) {
        Eigen::Isometry3d f=Eigen::Isometry3d::Identity();f.linear()=rotation;f.translation()=o.reference.translation()+delta;
        if(o.requireVertical && verticalError(f,o)>pi/180)return;
        if((delta.array()<o.minimumOffset.array()-1e-10).any() || (delta.array()>o.maximumOffset.array()+1e-10).any())return;
        if(std::none_of(out.begin(),out.end(),[&](const auto& x){return x.matrix().isApprox(f.matrix(),1e-8);}))out.push_back(f);
    };
    append(Eigen::Vector3d::Zero(),o.reference.linear());
    // Interleave orientations at the same translation instead of exhausting one
    // orientation's spatial samples before considering the opposite axis sign.
    const int positions=std::max(1,o.candidateBudget/int(rotations.size()));
    for(int i=0;i<positions;++i) {
        Eigen::Vector3d fraction;
        if(i==0) fraction.setConstant(.5);
        else if(i<=27) {int k=i-1;for(int j=0;j<3;++j){fraction[j]=double(k%3)/2;k/=3;}}
        else fraction={halton(i-26,2),halton(i-26,3),halton(i-26,5)};
        const Eigen::Vector3d delta=o.minimumOffset+fraction.cwiseProduct(o.maximumOffset-o.minimumOffset);
        for(const auto& r:rotations)append(delta,r);
    }
    return out;
}

PlacementSearchResult PlacementSearch::run(const PlacementSearchOptions& o,const Evaluator& evaluate,
    const Cancelled& cancelled,const Progress& progress) {
    PlacementSearchResult result;
    if(!evaluate || o.endpointBudget<1 || o.fullBudget<1 || o.resultCount<1)throw std::runtime_error("Invalid placement search budget");
    auto candidates=frames(o);
    std::vector<PlacementCandidate> ranked;
    auto check=[&](PlacementCandidate& c,PlacementCheck stage) {
        if(stopped(cancelled))return false;
        c.evaluation=evaluate(c.frame,stage);++result.evaluated;
        return !stopped(cancelled);
    };
    auto coarse=[&](const std::vector<Eigen::Isometry3d>& frames) {
        for(std::size_t i=0;i<frames.size();++i) {
            PlacementCandidate c;c.frame=frames[i];c.verticalError=verticalError(c.frame,o);
            c.referenceDistance=(c.frame.translation()-o.reference.translation()).norm()+
                .15*Eigen::Quaterniond(c.frame.linear()).angularDistance(Eigen::Quaterniond(o.reference.linear()));
            if(progress)progress("代表点筛选",i,frames.size());
            if(!check(c,PlacementCheck::Representative))return;
            ranked.push_back(std::move(c));
        }
    };
    coarse(candidates);
    if(stopped(cancelled)){result.cancelled=true;return result;}
    std::sort(ranked.begin(),ranked.end(),better);
    // Local refinement around the strongest numerical basins, still in the
    // original fixed search box. Reference never changes between attempts.
    std::vector<Eigen::Isometry3d> refinement;
    for(std::size_t i=0;i<std::min<std::size_t>(6,ranked.size());++i)for(int j=0;j<3;++j)for(int sign:{-1,1}) {
        auto f=ranked[i].frame;f.translation()[j]+=sign*(o.maximumOffset[j]-o.minimumOffset[j])/8;
        const Eigen::Vector3d delta=f.translation()-o.reference.translation();
        if((delta.array()>=o.minimumOffset.array()-1e-10).all() && (delta.array()<=o.maximumOffset.array()+1e-10).all())refinement.push_back(f);
    }
    coarse(refinement);
    if(stopped(cancelled)){result.cancelled=true;return result;}
    if(o.rotate) {
        std::vector<Eigen::Isometry3d> yawRefinement;
        for(std::size_t i=0;i<std::min<std::size_t>(6,ranked.size());++i)for(int sign:{-1,1}) {
            auto f=ranked[i].frame;f.linear()=Eigen::AngleAxisd(sign*pi/4,Eigen::Vector3d::UnitZ()).toRotationMatrix()*f.linear();
            if(!o.requireVertical || verticalError(f,o)<=pi/180)yawRefinement.push_back(f);
        }
        coarse(yawRefinement);
    }
    std::string lastFailure;
    auto finish=[&]() {
        std::sort(ranked.begin(),ranked.end(),better);
        std::vector<PlacementCandidate> controls;
        for(std::size_t i=0;i<std::min<std::size_t>(o.endpointBudget,ranked.size());++i) {
            auto c=ranked[i];if(c.evaluation.coverage<1-1e-8)continue;
            if(progress)progress("全部原始点验证",i,std::min<std::size_t>(o.endpointBudget,ranked.size()));
            if(!check(c,PlacementCheck::AllControls))return;
            if(c.evaluation.coverage>=1-1e-8)controls.push_back(std::move(c));
        }
        std::sort(controls.begin(),controls.end(),better);
        for(std::size_t i=0;i<std::min<std::size_t>(o.fullBudget,controls.size());++i) {
            auto c=controls[i];if(progress)progress("完整插补与连续性验证",i,std::min<std::size_t>(o.fullBudget,controls.size()));
            if(!check(c,PlacementCheck::FullPath))return;
            if(c.evaluation.fullPath && c.evaluation.coverage>=1-1e-8 && c.evaluation.maxJointStep<pi)result.candidates.push_back(std::move(c));
            else if(!c.evaluation.detail.empty())lastFailure=c.evaluation.detail;
        }
    };
    finish();
    // A soft preference is relaxed only when no preferred placement passed the
    // full path. Each tilt is measured against the original requested axis.
    if(result.candidates.empty() && !stopped(cancelled) && !o.requireVertical && o.rotate && o.verticalAxis>=0) {
        std::vector<Eigen::Isometry3d> tilted;
        for(std::size_t i=0;i<std::min<std::size_t>(8,ranked.size());++i)for(int axis:{0,1})for(int sign:{-1,1}) {
            auto f=ranked[i].frame;f.linear()=Eigen::AngleAxisd(sign*pi/12,Eigen::Vector3d::Unit(axis)).toRotationMatrix()*f.linear();tilted.push_back(f);
        }
        ranked.clear();coarse(tilted);finish();
    }
    result.cancelled=stopped(cancelled);
    if(result.cancelled){result.candidates.clear();result.message="搜索已取消";return result;}
    std::sort(result.candidates.begin(),result.candidates.end(),better);
    std::vector<PlacementCandidate> distinct;
    for(const auto& c:result.candidates)if(std::none_of(distinct.begin(),distinct.end(),[&](const auto& d){return c.frame.matrix().isApprox(d.frame.matrix(),1e-7);}))distinct.push_back(c);
    if(distinct.size()>std::size_t(o.resultCount))distinct.resize(o.resultCount);
    result.candidates=std::move(distinct);
    result.message=result.candidates.empty()?"本次搜索范围和预算内未找到完整轨迹可解且无整圈跳变的方案；可扩大范围或提高搜索精度。":"已找到通过完整轨迹逆解与连续性检查的候选位置；碰撞尚未检查。";
    if(result.candidates.empty() && !lastFailure.empty())result.message+="\n最近一次完整验证："+lastFailure;
    return result;
}

PlacementSearchResult searchTrajectoryPlacement(const PlacementSearchRequest& request,const PlacementSearchOptions& options,
    const PlacementSearch::Cancelled& cancelled,const PlacementSearch::Progress& progress) {
    if(request.localMoves.empty())throw std::runtime_error("没有可搜索的轨迹控制点");
    const bool coordinated=bool(request.coordinated.forward);
    auto ik=coordinated?rws_native_planning::CartesianMultiIkOptions{}:ProgramDemoTrajectory::ikModel(
        request.document,request.basePath,request.robotId,request.names,request.seed,request.forward);
    if(!coordinated)for(std::size_t j=0;j<request.seed.size();++j)
        if(!std::isfinite(request.seed[j]) || request.seed[j]<ik.lower[j] || request.seed[j]>ik.upper[j])throw std::runtime_error("当前关节超出限位，请先调整至有效姿态");
    // Each candidate uses the same captured seed and hard pose tolerances.
    auto evaluate=[&](const Eigen::Isometry3d& frame,PlacementCheck stage) {
        PlacementEvaluation e;
        try {
            if(stopped(cancelled))return e;
            const auto keep=indices(request.localMoves.size(),stage==PlacementCheck::Representative?24:request.localMoves.size());
            if(!coordinated && stage!=PlacementCheck::FullPath) {
                rws_native_planning::StoredMotionPlan source;source.robotId=request.robotId;source.jointNames=request.names;
                for(auto i:keep){robottrajectory::TimedCartesianPoint p;p.tcpPose=frame*request.localMoves[i].pose;source.cartesianControlPoints.points.push_back(p);}
                auto opts=ik;opts.seedCount=stage==PlacementCheck::Representative?8:24;
                opts.cancelled=cancelled;opts.maxIterations=stage==PlacementCheck::Representative?70:100;
                auto solved=rws_native_planning::ProjectTrajectoryInverseKinematics::solveAllCartesianControlPoints(source,opts);
                std::size_t legal=0;for(const auto& layer:solved.layers)if(!layer.candidates.empty())++legal;
                e.coverage=double(legal)/keep.size();e.pointCount=keep.size();
                if(solved.success && stage==PlacementCheck::AllControls) {
                    auto chosen=ProgramDemoTrajectory::select(std::move(solved),request.seed,cancelled);
                    limits(e,chosen.trajectory,ik.lower,ik.upper);
                    for(std::size_t i=1;i<chosen.trajectory.points.size();++i)for(std::size_t j=0;j<request.names.size();++j)
                        e.maxJointStep=std::max(e.maxJointStep,std::abs(chosen.trajectory.points[i].q[j]-chosen.trajectory.points[i-1].q[j]));
                }
                return e;
            }
            robottrajectory::JointTrajectory trajectory;
            std::vector<double> lower,upper;
            if(coordinated) {
                auto model=request.coordinated;const auto forward=model.forward;
                const Eigen::Isometry3d local=request.referenceWorkpiece.inverse()*frame;
                model.forward=[forward,local](const auto& q){auto f=forward(q);f.worldWorkpiece=f.worldWorkpiece*local;return f;};
                model.deviceForward={};
                rws_native_planning::StoredMotionPlan source;source.robotId=model.robotId;source.jointNames=model.jointNames;
                if(stage==PlacementCheck::FullPath && !request.coordinatedSource.cartesianControlPoints.empty())source=request.coordinatedSource;
                else if(stage==PlacementCheck::FullPath) {
                    std::size_t corners=0;
                    for(const auto& s:ProgramDemoTrajectory::sample(request.localMoves,request.frameRate,corners,cancelled))source.cartesianControlPoints.points.push_back(s.point);
                } else for(auto i:keep){robottrajectory::TimedCartesianPoint p;p.time=double(i);p.tcpPose=request.localMoves[i].pose;source.cartesianControlPoints.points.push_back(p);}
                auto opts=request.coordinatedOptions;opts.cancelled=cancelled;opts.useGpu=false;
                // Prescribed template rows correspond to the original controls;
                // representative screening is kinematic only and does not claim
                // full-path acceptance. Full validation retains prescribed rows.
                if(stage!=PlacementCheck::FullPath){opts.externalPolicy=rws_native_planning::ExternalAxisPolicy::Free;opts.externalPositions.clear();}
                if(stage!=PlacementCheck::FullPath){opts.maxTranslationStep=1;opts.maxRotationStep=pi;opts.maxJointStep=pi;opts.maxIterations=120;}
                else opts.progress=[&](auto n,auto total){if(progress)progress("联合逆解完整验证",n,total);};
                const auto solved=rws_native_planning::CoordinatedTrajectoryInverseKinematics::solve(source,model,opts);
                e.coverage=solved.success?1:double(solved.failedSourcePoint)/std::max<std::size_t>(1,source.cartesianControlPoints.points.size());
                e.pointCount=source.cartesianControlPoints.points.size();e.detail=solved.message;
                if(!solved.success)return e;
                if(stage!=PlacementCheck::FullPath)return e;
                trajectory=solved.plan.trajectory;e.maxPositionError=solved.maxPositionError;e.maxOrientationError=solved.maxOrientationError;
                e.collisionChecked=solved.collisionChecked;
                for(const auto& b:model.bounds){lower.push_back(b.lower);upper.push_back(b.upper);}
                for(std::size_t i=1;i<trajectory.points.size();++i)for(std::size_t j=0;j<model.jointNames.size();++j)
                    e.maxJointStep=std::max(e.maxJointStep,std::abs(trajectory.points[i].q[j]-trajectory.points[i-1].q[j]));
            } else {
                auto prepared=ProgramDemoTrajectory::prepare(request.document,request.basePath,request.robotId,request.names,
                    placed(request,frame),request.seed,request.forward,request.frameRate,cancelled,
                    [&](int stage,auto n,auto total){if(progress)progress(stage==2?"选择连续逆解分支":"完整插补点逆解",n,total);},"cpu",true);
                e.coverage=1;e.pointCount=prepared.trajectory.points.size();e.maxPositionError=prepared.maxPositionError;
                e.maxOrientationError=prepared.maxOrientationError;e.maxJointStep=prepared.maxLinearJointDelta;
                e.interpolationPositionError=prepared.maxInterpolationPositionError;e.interpolationOrientationError=prepared.maxInterpolationOrientationError;
                trajectory=std::move(prepared.trajectory);lower=ik.lower;upper=ik.upper;
                if(ik.model.worldGeometricJacobian) {
                    e.minimumJacobianSigma=std::numeric_limits<double>::infinity();
                    for(auto i:indices(trajectory.points.size(),32)) {
                        const auto& q=trajectory.points[i].q;const auto tcp=ik.model.worldForwardKinematics(q);
                        Eigen::Matrix<double,6,6> j;
                        if(ik.model.worldGeometricJacobian(q,tcp,j)) {
                            j.bottomRows<3>()*=.3;
                            e.minimumJacobianSigma=std::min(e.minimumJacobianSigma,j.jacobiSvd().singularValues().minCoeff());
                        }
                    }
                    if(!std::isfinite(e.minimumJacobianSigma))e.minimumJacobianSigma=0;
                }
            }
            limits(e,trajectory,lower,upper);e.fullPath=true;
        } catch(const std::exception& error) {e.detail=error.what();}
        return e;
    };
    return PlacementSearch::run(options,evaluate,cancelled,progress);
}
}
