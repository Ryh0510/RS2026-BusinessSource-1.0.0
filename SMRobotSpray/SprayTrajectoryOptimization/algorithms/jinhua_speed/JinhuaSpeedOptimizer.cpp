#include "JinhuaSpeedOptimizer.h"
#include "../chaomai_plane/planning/NativeGaussianInfluence.h"
#include <SprayThicknessPrediction/ThicknessPrediction.h>
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <unordered_set>
extern "C" void predict_row(const double*,int,const double*,const double*,int,const double*,int,const int*,int,const double*,double*,double*,float*,int);
namespace jinhua_speed {
void Context::check()const {if(cancelled.load())throw std::runtime_error("Cancelled.");}
void Context::report(double value,const std::string& text)const {check();if(progress)progress(value,text);}
Parameters defaultParameters() {
    const spraythickness::PaperGaussianParameters d;const spraythickness::HeatHistoryParameters h;
    return {d.amplitudeMillimeters,d.rotationRadians,d.phiOffsetRadians,d.psiOffsetRadians,d.sigmaPhiRadians,d.sigmaPsiRadians,
        d.referenceDistanceMeters*1000,d.referenceAngleDegrees,d.referenceExposureSeconds,1.,h.correctionAmplitude,
        h.historyScaleSeconds,h.referenceHistorySeconds,h.coolingTimeSeconds,h.activityThresholdRatio,1e-10,.01,1.,1.,1.};
}
namespace {
constexpr double pi=3.14159265358979323846;
using Vector=Eigen::VectorXd;
struct Sample {int edge;double fraction,weight;std::array<double,14> data;};
struct Pair {int a,b;};
struct Data {std::vector<Vec> positions,normals;std::vector<double> weights;std::vector<Sample> samples;native_gaussian::Influences influence;std::vector<Pair> pairs;};
Vec vec(const Eigen::Vector3d& p){return {p.x(),p.y(),p.z()};}
Eigen::Vector3d eigen(Vec p){return {p[0],p[1],p[2]};}

struct CellHash {
    size_t operator()(const std::array<long long,3>& c)const {
        size_t h=0;for(auto x:c)h^=std::hash<long long>{}(x)+0x9e3779b9+(h<<6)+(h>>2);return h;
    }
};
// A geometric neighborhood, independent of TCP order, part axis or model name.
// Normal and tangent checks avoid coupling nearby opposing walls or sharp folds.
std::vector<Pair> surfacePairs(const std::vector<Vec>& p,const std::vector<Vec>& normals,double area,const Context& ctx) {
    std::vector<int> unique(p.size());std::iota(unique.begin(),unique.end(),0);
    std::sort(unique.begin(),unique.end(),[&](int a,int b){return p[a]<p[b];});
    unique.erase(std::unique(unique.begin(),unique.end(),[&](int a,int b){return p[a]==p[b];}),unique.end());
    if(unique.size()<2)return {};
    const double radius=3*std::sqrt(area/unique.size());if(!(radius>0))return {};
    auto cell=[&](Vec v){return std::array<long long,3>{static_cast<long long>(std::floor(v[0]/radius)),static_cast<long long>(std::floor(v[1]/radius)),static_cast<long long>(std::floor(v[2]/radius))};};
    std::unordered_map<std::array<long long,3>,std::vector<int>,CellHash> cells;
    for(int i:unique)cells[cell(p[i])].push_back(i);
    std::unordered_set<unsigned long long> used;std::vector<Pair> result;
    for(size_t k=0;k<unique.size();++k) {
        if(k%128==0)ctx.check();const int i=unique[k];const auto c=cell(p[i]);
        const auto ni=eigen(normals[i]).normalized();std::vector<std::pair<double,int>> near;
        for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y)for(int z=-1;z<=1;++z) {
            const auto found=cells.find({c[0]+x,c[1]+y,c[2]+z});if(found==cells.end())continue;
            for(int j:found->second) {
                if(i==j)continue;const Eigen::Vector3d delta=eigen(p[j])-eigen(p[i]);const double d2=delta.squaredNorm();
                if(d2<1e-16||d2>radius*radius)continue;const auto nj=eigen(normals[j]).normalized();
                if(!ni.allFinite()||!nj.allFinite()||ni.dot(nj)<.5)continue;
                if(std::abs(delta.dot(ni))>.65*std::sqrt(d2)||std::abs(delta.dot(nj))>.65*std::sqrt(d2))continue;
                near.push_back({d2,j});
            }
        }
        const size_t n=std::min<size_t>(6,near.size());std::partial_sort(near.begin(),near.begin()+n,near.end());
        for(size_t j=0;j<n;++j) {
            const auto a=std::min(i,near[j].second),b=std::max(i,near[j].second);
            const auto key=(static_cast<unsigned long long>(a)<<32)|static_cast<unsigned>(b);
            if(used.insert(key).second)result.push_back({a,b});
        }
    }
    return result;
}
double localEnergy(const Vector& h,const std::vector<Pair>& pairs) {
    double energy=0;for(auto pair:pairs){const double d=h[pair.a]-h[pair.b];energy+=d*d;}
    return energy/std::max<size_t>(1,pairs.size());
}

void validate(const Plan& plan,const Options& o) {
    if(!std::isfinite(o.localUniformityWeight)||o.localUniformityWeight<0||!std::isfinite(o.spreadPenalty)||o.spreadPenalty<=0)throw std::runtime_error("Invalid uniformity penalty.");
    if(plan.poses.size()<2 || plan.poses.size()!=plan.times.size() || plan.spray.size()!=plan.times.size())throw std::runtime_error("Invalid trajectory sizes.");
    if(!std::isfinite(o.minimumSpeed)||!std::isfinite(o.maximumSpeed)||!std::isfinite(o.maximumNeighborRatio)||!std::isfinite(o.maximumTimeStep)||!std::isfinite(o.spatialStep)||!std::isfinite(o.smoothness)||o.smoothness<0||o.trainingSamples>200000||o.validationSamples>200000||o.iterations>2000)throw std::runtime_error("Nonfinite or excessive optimizer options.");
    if(!(o.minimumSpeed>0&&o.maximumSpeed>=o.minimumSpeed&&o.maximumNeighborRatio>=1&&o.maximumTimeStep>=.001&&o.spatialStep>0&&o.trainingSamples>=64&&o.validationSamples>=64&&o.iterations>0))throw std::runtime_error("Invalid speed optimization options.");
    if(!std::isfinite(o.maximumThicknessSpread)||o.maximumThicknessSpread<0||!std::isfinite(o.maximumCvPercent)||o.maximumCvPercent<=0||!std::isfinite(o.spreadSmoothing)||o.spreadSmoothing<=0)throw std::runtime_error("Invalid spread/CV goal.");
    for(size_t k=0;k<plan.poses.size();++k) {
        if(!plan.poses[k].matrix().allFinite() || !std::isfinite(plan.times[k]) || (k&&plan.times[k]<=plan.times[k-1]))throw std::runtime_error("Nonfinite pose or nonmonotonic time.");
        if((plan.poses[k].linear().transpose()*plan.poses[k].linear()-Eigen::Matrix3d::Identity()).norm()>1e-5 || std::abs(plan.poses[k].linear().determinant()-1)>1e-5)throw std::runtime_error("Invalid TCP rotation.");
    }
}
Vector durations(const Plan& plan) {Vector t(plan.times.size()-1);for(int k=0;k<t.size();++k)t[k]=plan.times[k+1]-plan.times[k];return t;}
Vector lengths(const Plan& plan) {Vector s(plan.times.size()-1);for(int k=0;k<s.size();++k)s[k]=(plan.poses[k+1].translation()-plan.poses[k].translation()).norm();return s;}
Data build(const Surface& mesh,const Plan& plan,const Parameters& cfg,const Options& o,bool fine,const Context& ctx,double begin,double span) {
    Data data;std::vector<double> cumulative;double area=0;
    for(const auto& tri:mesh.triangles) {
        const double a=.5*(eigen(tri[1])-eigen(tri[0])).cross(eigen(tri[2])-eigen(tri[0])).norm();
        if(!std::isfinite(a)||a<1e-15)throw std::runtime_error("Nonfinite/degenerate mesh triangle.");
        area+=a;cumulative.push_back(area);
    }
    if(!(area>0))throw std::runtime_error("Empty surface.");
    const int count=fine?o.validationSamples:o.trainingSamples;
    if(mesh.positions.size()!=mesh.normals.size())throw std::runtime_error("Analysis vertex/normal count mismatch.");
    for(int k=0;k<count;++k) {
        if(!mesh.positions.empty()) {
            const auto index=std::min(mesh.positions.size()-1,size_t((k+(fine?.38196601125:.5))*mesh.positions.size()/count));
            data.positions.push_back(mesh.positions[index]);data.normals.push_back(mesh.normals[index]);data.weights.push_back(1./count);
            continue;
        }
        const double quantile=(k+(fine?.38196601125:.5))*area/count;
        const auto index=std::min(mesh.triangles.size()-1,size_t(std::lower_bound(cumulative.begin(),cumulative.end(),quantile)-cumulative.begin()));
        const auto& t=mesh.triangles[index];const auto a=eigen(t[0]),b=eigen(t[1]),c=eigen(t[2]);
        // Distinct, deterministic barycentric validation samples; no changed mask.
        const double u=fine?std::sqrt(std::fmod((k+1)*.7548776662466927,1.)):std::sqrt(2./3.);
        const double v=fine?std::fmod((k+1)*.5698402909980532,1.):.5;
        data.positions.push_back(vec((1-u)*a+u*(1-v)*b+u*v*c));data.normals.push_back(vec((b-a).cross(c-a).normalized()));data.weights.push_back(1./count);
    }
    if(!fine)for(const auto index:o.criticalVertices) {
        if(index>=mesh.positions.size())throw std::runtime_error("Critical vertex is outside original analysis mesh.");
        data.positions.push_back(mesh.positions[index]);data.normals.push_back(mesh.normals[index]);
        // Critical points constrain extrema; they do not change population CV weights.
        data.weights.push_back(0.);
    }
    if(!fine)data.pairs=surfacePairs(data.positions,data.normals,area,ctx);
    const double spatial=o.spatialStep*(fine?.5:1.);const double timeStep=o.maximumTimeStep*(fine?.5:1.);
    const auto lens=lengths(plan);const auto original=durations(plan);
    Eigen::Vector3d axis=Eigen::Vector3d::UnitZ();if(o.negativeZ)axis=-axis;
    const Eigen::Vector3d localMajor=(o.feedAxis-axis*axis.dot(o.feedAxis)).normalized();
    if(!localMajor.allFinite())throw std::runtime_error("Feed axis is parallel to spray axis.");
    for(int edge=0;edge<lens.size();++edge) {
        ctx.check();if(!plan.spray[edge])continue;
        const Eigen::Quaterniond qa(plan.poses[edge].linear()),qb(plan.poses[edge+1].linear());
        const double angle=qa.angularDistance(qb);
        const double maximumDuration=lens[edge]>1e-9?std::max(original[edge],lens[edge]/o.minimumSpeed):original[edge];
        const int n=std::max({1,int(std::ceil(lens[edge]/spatial)),int(std::ceil(angle/(o.angularStep*(fine?.5:1.)))),int(std::ceil(maximumDuration/timeStep))});
        for(int k=0;k<n;++k) {
            const double f=(k+.5)/n;const auto rotation=qa.slerp(f,qb).toRotationMatrix();const Eigen::Vector3d p=(1-f)*plan.poses[edge].translation()+f*plan.poses[edge+1].translation();
            const Eigen::Vector3d d=rotation*axis,major=rotation*localMajor,minor=d.cross(major).normalized();
            data.samples.push_back({edge,f,1./n,{p.x(),p.y(),p.z(),d.x(),d.y(),d.z(),major.x(),major.y(),major.z(),minor.x(),minor.y(),minor.z(),0,1}});
        }
    }
    if(data.samples.empty()||data.samples.size()>2000000)throw std::runtime_error("Empty/excessive exposure quadrature.");
    std::vector<std::array<double,14>> packed;for(const auto& s:data.samples)packed.push_back(s.data);
    ctx.report(begin,"Building exact Gaussian/mesh visibility influences: "+std::to_string(data.positions.size())+" surface samples, "+std::to_string(packed.size())+" exposure samples");
    data.influence=native_gaussian::buildInfluences(reinterpret_cast<const double*>(mesh.triangles.data()),int(mesh.triangles.size()),reinterpret_cast<const double*>(data.positions.data()),reinterpret_cast<const double*>(data.normals.data()),int(data.positions.size()),
        reinterpret_cast<const double*>(packed.data()),int(packed.size()),cfg.data(),8,ctx.cancelled,[&](int done,int total){ctx.report(begin+span*done/total,"Surface influences "+std::to_string(done)+" / "+std::to_string(total));});
    return data;
}
struct Evaluation {Vector field,gradient;double objective=0;};
Evaluation evaluate(const Data& data,const Vector& t,const Parameters& cfg,double target,bool gradient,const Context& ctx,const Vector* fieldDerivatives=nullptr) {
    const int n=int(t.size()),ns=int(data.samples.size());Vector prefix(n+1);prefix[0]=0;for(int k=0;k<n;++k)prefix[k+1]=prefix[k]+t[k];
    std::vector<double> times(ns),dt(ns);for(int k=0;k<ns;++k){const auto& s=data.samples[k];times[k]=prefix[s.edge]+s.fraction*t[s.edge];dt[k]=s.weight*t[s.edge];}
    Evaluation out;out.field=Vector::Zero(data.positions.size());out.gradient=Vector::Zero(n);
    Vector gtime=Vector::Zero(ns),gdt=Vector::Zero(ns);
    const double scale=cfg[11],cool=cfg[13],reference=std::exp(-cfg[12]/scale);
    for(size_t vertex=0;vertex<data.influence.size();++vertex) {
        if(vertex%128==0)ctx.check();const auto& row=data.influence[vertex];
        std::vector<double> taus,decays,factors;double tau=0,last=0,h=0;
        if(gradient){taus.reserve(row.size());decays.reserve(row.size());factors.reserve(row.size());}
        for(const auto& entry:row) {
            const int k=entry.sample;const double decay=cfg[17]?std::exp(-std::max(0.,times[k]-last)/cool):0.;
            tau=tau*decay+(cfg[17]&&entry.active?dt[k]:0.);
            const double factor=cfg[17]?std::max(1.,1+cfg[10]*(std::exp(-tau/scale)-reference)):1.;
            h+=1000*entry.rate*dt[k]*factor;last=times[k];
            if(gradient){taus.push_back(tau);decays.push_back(decay);factors.push_back(factor);}
        }
        out.field[vertex]=h;const double residual=h/target-1;out.objective+=data.weights[vertex]*residual*residual;
        if(!gradient)continue;
        const double dh=fieldDerivatives?(*fieldDerivatives)[vertex]:2*data.weights[vertex]*residual/target;double adj=0;
        for(int i=int(row.size())-1;i>=0;--i) {
            const auto& entry=row[i];const int k=entry.sample;const double rate=1000*entry.rate;
            gdt[k]+=dh*rate*factors[i];
            const double derivative=cfg[17]&&factors[i]>1?-cfg[10]/scale*std::exp(-taus[i]/scale):0.;
            adj+=dh*rate*dt[k]*derivative;
            if(cfg[17]) {
                if(entry.active)gdt[k]+=adj;
                const double prev=i?taus[i-1]:0.;const double gapDerivative=-adj*prev*decays[i]/cool;
                gtime[k]+=gapDerivative;if(i)gtime[row[i-1].sample]-=gapDerivative;
                adj*=decays[i];
            }
        }
    }
    if(gradient) {
        Vector timePerEdge=Vector::Zero(n);
        for(int k=0;k<ns;++k){const auto& s=data.samples[k];out.gradient[s.edge]+=s.weight*gdt[k]+s.fraction*gtime[k];timePerEdge[s.edge]+=gtime[k];}
        double suffix=0;for(int k=n-1;k>=0;--k){out.gradient[k]+=suffix;suffix+=timePerEdge[k];}
    }
    return out;
}
Evaluation evaluateCv(const Data& data,const Vector& t,const Parameters& cfg,bool gradient,const Context& ctx) {
    auto forward=evaluate(data,t,cfg,1,false,ctx);double mean=0,second=0;
    for(int k=0;k<forward.field.size();++k){mean+=data.weights[k]*forward.field[k];second+=data.weights[k]*forward.field[k]*forward.field[k];}
    if(!(mean>1e-12))throw std::runtime_error("Zero coating during CV optimization.");
    const double effectiveTarget=second/mean;
    auto result=gradient?evaluate(data,t,cfg,effectiveTarget,true,ctx):std::move(forward);
    result.objective=second/(mean*mean)-1;
    if(gradient)result.gradient*=effectiveTarget*effectiveTarget/(mean*mean);
    return result;
}
Evaluation evaluateUniformity(const Data& data,const Vector& t,const Parameters& cfg,const Options& o,bool gradient,const Context& ctx) {
    auto forward=evaluate(data,t,cfg,1,false,ctx);const auto& h=forward.field;
    double mean=0,second=0;
    for(int k=0;k<h.size();++k){mean+=data.weights[k]*h[k];second+=data.weights[k]*h[k]*h[k];}
    if(!(mean>1e-12))throw std::runtime_error("Zero coating during uniformity optimization.");
    // CV never switches off below the acceptance threshold. No target thickness
    // or fixed mean is imposed; normalization avoids favoring a thinner coating.
    double loss=std::max(0.,second/(mean*mean)-1.);
    Vector derivative(h.size());for(int k=0;k<h.size();++k)derivative[k]=2*data.weights[k]*(h[k]/(mean*mean)-second/(mean*mean*mean));
    const double energy=localEnergy(h,data.pairs),weight=o.localUniformityWeight;
    loss+=weight*energy/(mean*mean);
    for(auto pair:data.pairs) {
        const double g=2*weight*(h[pair.a]-h[pair.b])/(std::max<size_t>(1,data.pairs.size())*mean*mean);
        derivative[pair.a]+=g;derivative[pair.b]-=g;
    }
    for(int k=0;k<h.size();++k)derivative[k]-=2*weight*energy/(mean*mean*mean)*data.weights[k];
    // Spread is a guard, not the primary objective. Its soft extrema are used
    // only during solving; acceptance uses the actual full-model max minus min.
    if(o.maximumThicknessSpread>0) {
        const double high=h.maxCoeff(),low=h.minCoeff(),temperature=o.spreadSmoothing;
        Vector upper=((h.array()-high)/temperature).exp(),lower=((low-h.array())/temperature).exp();
        const double sumUpper=upper.sum(),sumLower=lower.sum();
        const double softRange=high-low+temperature*(std::log(sumUpper)+std::log(sumLower));
        const double excess=std::max(0.,softRange/o.maximumThicknessSpread-1.);
        loss+=o.spreadPenalty*excess*excess;
        derivative+=2*o.spreadPenalty*excess/o.maximumThicknessSpread*(upper/sumUpper-lower/sumLower);
    }
    auto result=gradient?evaluate(data,t,cfg,1,true,ctx,&derivative):std::move(forward);
    result.objective=loss;return result;
}
Json metrics(const Vector& h,const std::vector<double>& weights,double target) {
    double sum=0,square=0,within=0,covered=0,maxerror=0;std::vector<double> sorted(h.data(),h.data()+h.size());std::sort(sorted.begin(),sorted.end());
    for(int k=0;k<h.size();++k){sum+=weights[k]*h[k];square+=weights[k]*h[k]*h[k];const double error=std::abs(h[k]/target-1);maxerror=std::max(maxerror,error);if(error<=.1)within+=weights[k];if(h[k]>.01*target)covered+=weights[k];}
    return {{"spread_um",h.maxCoeff()-h.minCoeff()},{"min_um",h.minCoeff()},{"max_um",h.maxCoeff()},{"mean_um",sum},{"cv_percent",100*std::sqrt(std::max(0.,square-sum*sum))/std::max(sum,1e-30)},
        {"rms_relative_error_percent",100*std::sqrt(std::max(0.,square/(target*target)-2*sum/target+1))},{"max_relative_error_percent",maxerror*100},
        {"p05_um",sorted[size_t(.05*(sorted.size()-1))]},{"p95_um",sorted[size_t(.95*(sorted.size()-1))]},
        {"area_within_baseline_mean_10percent",within},{"covered_area_fraction",covered},{"sample_count",h.size()}};
}
Vector project(Vector logSpeed,const Options& o,const Vector& lens) {
    const double lo=std::log(o.minimumSpeed),hi=std::log(o.maximumSpeed),change=std::log(o.maximumNeighborRatio);
    for(int i=0;i<logSpeed.size();++i)logSpeed[i]=std::clamp(logSpeed[i],lo,hi);
    // Alternating sweeps give a feasible Lipschitz speed envelope in log space.
    for(int repeat=0;repeat<4;++repeat) {
        for(int k=1;k<logSpeed.size();++k)if(lens[k]>1e-9&&lens[k-1]>1e-9)logSpeed[k]=std::clamp(logSpeed[k],logSpeed[k-1]-change,logSpeed[k-1]+change);
        for(int k=int(logSpeed.size())-2;k>=0;--k)if(lens[k]>1e-9&&lens[k+1]>1e-9)logSpeed[k]=std::clamp(logSpeed[k],logSpeed[k+1]-change,logSpeed[k+1]+change);
    }
    return logSpeed;
}
Vector timing(const Vector& logSpeed,const Vector& lens,const Vector& original) {
    Vector t=original;for(int k=0;k<t.size();++k)if(lens[k]>1e-9)t[k]=lens[k]/std::exp(logSpeed[k]);return t;
}
void regularize(Evaluation& e,const Vector& logSpeed,double weight) {
    for(int i=1;i<logSpeed.size();++i){const double d=logSpeed[i]-logSpeed[i-1],w=weight/logSpeed.size();e.objective+=w*d*d;e.gradient[i]+=2*w*d;e.gradient[i-1]-=2*w*d;}
}
Result finish(const Surface& mesh,const Plan& original,const Plan& candidate,const Parameters& cfg,const Options& o,const Context& ctx,Json info) {
    auto dense=build(mesh,original,cfg,o,true,ctx,.65,.26);
    const auto before=evaluate(dense,durations(original),cfg,1,false,ctx);const double target=std::inner_product(dense.weights.begin(),dense.weights.end(),before.field.data(),0.);
    if(!(target>1e-12))throw std::runtime_error("No positive baseline coating: verify model/TCP frame and spray direction.");
    const auto after=evaluate(dense,durations(candidate),cfg,target,false,ctx);
    const auto b=metrics(before.field,dense.weights,target),a=metrics(after.field,dense.weights,target);
    const bool improved=a["cv_percent"].get<double>()<b["cv_percent"].get<double>()-1e-5 && a["rms_relative_error_percent"].get<double>()<b["rms_relative_error_percent"].get<double>();
    double maxPose=0,minSpeed=1e100,maxSpeed=0,ratio=1.;const auto lens=lengths(original),t=durations(candidate);double previous=0;
    for(int k=0;k<t.size();++k) {
        maxPose=std::max(maxPose,(original.poses[k].matrix()-candidate.poses[k].matrix()).norm());
        if(lens[k]>1e-9){const double speed=lens[k]/t[k];minSpeed=std::min(minSpeed,speed);maxSpeed=std::max(maxSpeed,speed);if(previous>0)ratio=std::max(ratio,std::max(speed/previous,previous/speed));previous=speed;}
        else previous=0;
    }
    maxPose=std::max(maxPose,(original.poses.back().matrix()-candidate.poses.back().matrix()).norm());
    if(maxPose!=0 || original.spray!=candidate.spray || minSpeed<o.minimumSpeed-1e-6||maxSpeed>o.maximumSpeed+1e-6||ratio>o.maximumNeighborRatio+1e-8)throw std::runtime_error("Speed-only invariants failed.");
    info["before"]=b;info["after"]=a;info["dense_validation"]=a;info["accepted"]=improved;info["target_um"]=target;info["target_rule"]=mesh.positions.empty()?"Original area-weighted mean; no user target thickness":"Original equal-vertex mean; no user target thickness";
    info["minimum_speed_mm_s"]=minSpeed;info["maximum_speed_mm_s"]=maxSpeed;info["maximum_neighbor_speed_ratio"]=ratio;info["max_pose_matrix_error"]=maxPose;
    info["source_points"]=original.poses.size();info["output_points"]=candidate.poses.size();info["spray_flags_preserved"]=true;
    info["original_duration_s"]=original.times.back()-original.times.front();info["optimized_duration_s"]=candidate.times.back()-candidate.times.front();
    info["validation_spatial_step_mm"]=o.spatialStep/2;info["validation_time_step_s"]=o.maximumTimeStep/2;info["validation_surface_samples"]=dense.positions.size();
    info["scope"]=mesh.positions.empty()?"Complete STL area, area-stratified samples including zeros":"Original coating-analysis mesh, equal-vertex stratified samples including zeros; final acceptance requires full GPU coating-analysis validation";
    Result result;result.plan=candidate;result.report=std::move(info);result.validationField.positions=std::move(dense.positions);result.validationField.weights=std::move(dense.weights);
    result.validationField.before.assign(before.field.data(),before.field.data()+before.field.size());result.validationField.after.assign(after.field.data(),after.field.data()+after.field.size());return result;
}
}

Json localUniformityMetrics(const Surface& mesh,const std::vector<double>& values,const Options& o,const Context& ctx,std::vector<size_t>* worstVertices) {
    if(mesh.positions.size()!=values.size()||mesh.normals.size()!=values.size()||values.empty())throw std::runtime_error("Invalid spatial uniformity field.");
    double area=0;for(const auto& tri:mesh.triangles)area+=.5*(eigen(tri[1])-eigen(tri[0])).cross(eigen(tri[2])-eigen(tri[0])).norm();
    const auto pairs=surfacePairs(mesh.positions,mesh.normals,area,ctx);
    const Vector h=Eigen::Map<const Vector>(values.data(),values.size());const double mean=h.mean();
    const double energy=localEnergy(h,pairs);double worst=0;std::vector<double> contrast(values.size(),0.);
    for(auto pair:pairs){const double d=std::abs(h[pair.a]-h[pair.b]);worst=std::max(worst,d);contrast[pair.a]=std::max(contrast[pair.a],d);contrast[pair.b]=std::max(contrast[pair.b],d);}
    if(worstVertices) {
        std::vector<size_t> ids(values.size());std::iota(ids.begin(),ids.end(),0);const size_t n=std::min<size_t>(512,ids.size());
        std::partial_sort(ids.begin(),ids.begin()+n,ids.end(),[&](size_t a,size_t b){return contrast[a]>contrast[b];});
        for(size_t i=0;i<n;++i)if(contrast[ids[i]]>0)worstVertices->push_back(ids[i]);
    }
    return {{"local_neighbor_pairs",pairs.size()},{"local_neighbor_rms_um",std::sqrt(energy)},
        {"local_neighbor_rms_percent",100*std::sqrt(energy)/std::max(mean,1e-30)},
        {"local_neighbor_max_difference_um",worst},{"local_uniformity_weight",o.localUniformityWeight}};
}

Result optimize(const Surface& mesh,const Plan& original,const Parameters& cfg,const Options& o,const Context& ctx) {
    validate(original,o);auto data=build(mesh,original,cfg,o,false,ctx,.02,.26);
    const Vector lens=lengths(original),t0=durations(original);auto baseline=evaluate(data,t0,cfg,1,false,ctx);
    const double target=std::inner_product(data.weights.begin(),data.weights.end(),baseline.field.data(),0.);
    if(!(target>1e-12))throw std::runtime_error("No positive baseline coating: verify model/TCP coordinates and spray axis.");
    Vector speed(lens.size());for(int k=0;k<speed.size();++k)speed[k]=std::log(lens[k]>1e-9?lens[k]/t0[k]:o.minimumSpeed);
    if(!o.initialTimes.empty()) {
        if(o.initialTimes.size()!=original.times.size())throw std::runtime_error("Warm-start time count mismatch.");
        for(int k=0;k<speed.size();++k){const double dt=o.initialTimes[k+1]-o.initialTimes[k];if(!(dt>0)||!std::isfinite(dt))throw std::runtime_error("Invalid warm-start timing.");if(lens[k]>1e-9)speed[k]=std::log(lens[k]/dt);}
    }
    speed=project(speed,o,lens);Vector best=speed;double bestScore=1e100;int completed=0;
    const auto score=[&](const Evaluation& e) {
        const auto m=metrics(e.field,data.weights,target);
        double violation=m["cv_percent"].get<double>()/o.maximumCvPercent;
        if(o.maximumThicknessSpread>0)violation=std::max(violation,m["spread_um"].get<double>()/o.maximumThicknessSpread);
        return violation>1?1+violation:e.objective;
    };
    // No requested target thickness: minimize CV itself instead of penalizing
    // harmless changes of the global mean. Reuse the exact history adjoint:
    // with T=E[h^2]/E[h], grad(MSE_T)*T^2/E[h]^2 = grad(CV^2).
    auto objective=[&](const Vector& x,bool grad) {
        const Vector t=timing(x,lens,t0);auto e=evaluateUniformity(data,t,cfg,o,grad,ctx);
        if(grad)for(int k=0;k<x.size();++k)e.gradient[k]*=lens[k]>1e-9?-t[k]:0;
        regularize(e,x,o.smoothness);return e;
    };
    Evaluation current=objective(speed,true);const auto initialMetrics=metrics(baseline.field,data.weights,target);
    std::vector<Vector> steps,changes;int stalled=0;std::string termination="iteration_budget";
    for(int iteration=0;iteration<o.iterations;++iteration) {
        ctx.check();const auto m=metrics(current.field,data.weights,target);const double cv=m["cv_percent"];
        if(score(current)<bestScore){bestScore=score(current);best=speed;}
        Vector freeGradient=current.gradient;
        for(int k=0;k<speed.size();++k)if((speed[k]>=std::log(o.maximumSpeed)-1e-10&&freeGradient[k]<0)||(speed[k]<=std::log(o.minimumSpeed)+1e-10&&freeGradient[k]>0))freeGradient[k]=0;
        if(freeGradient.cwiseAbs().maxCoeff()<1e-12)break;
        Vector direction=freeGradient;std::vector<double> alpha(steps.size());
        for(int k=int(steps.size())-1;k>=0;--k){alpha[k]=steps[k].dot(direction)/changes[k].dot(steps[k]);direction-=alpha[k]*changes[k];}
        if(!steps.empty())direction*=steps.back().dot(changes.back())/changes.back().squaredNorm();
        for(size_t k=0;k<steps.size();++k){const double beta=changes[k].dot(direction)/changes[k].dot(steps[k]);direction+=steps[k]*(alpha[k]-beta);}
        direction=-direction;
        if(steps.empty())direction/=(direction.cwiseAbs().maxCoeff()/0.25);
        if(direction.cwiseAbs().maxCoeff()>.5)direction*=.5/direction.cwiseAbs().maxCoeff();
        bool accepted=false;Vector trial;Evaluation next;
        for(int attempt=0;attempt<2&&!accepted;++attempt) {
            if(attempt){steps.clear();changes.clear();direction=-freeGradient/freeGradient.cwiseAbs().maxCoeff()*.25;}
            double scale=1;
            for(int search=0;search<22;++search) {
                trial=project(speed+scale*direction,o,lens);const Vector delta=trial-speed;const double slope=current.gradient.dot(delta);
                if(delta.norm()<1e-10)break;
                if(slope<0){next=objective(trial,false);if(next.objective<=current.objective+1e-4*slope){accepted=true;break;}}
                scale*=.5;
            }
        }
        completed=iteration+1;
        if(accepted) {
            stalled=(current.objective-next.objective<1e-9)?stalled+1:0;
            next=objective(trial,true);const Vector displacement=trial-speed,difference=next.gradient-current.gradient;
            if(displacement.dot(difference)>1e-10*displacement.norm()*difference.norm()) {
                if(steps.size()==12){steps.erase(steps.begin());changes.erase(changes.begin());}
                steps.push_back(displacement);changes.push_back(difference);
            }
            speed=std::move(trial);current=std::move(next);
        }
        if(iteration%5==0||!accepted)ctx.report(.29+.34*completed/o.iterations,"Speed-only CV/L-BFGS iteration "+std::to_string(completed)+", training CV "+std::to_string(cv)+"%, spread "+std::to_string(m["spread_um"].get<double>())+" um, objective "+std::to_string(current.objective));
        if(!accepted){termination="no_feasible_descent";break;}
        if(stalled>=20){termination="objective_stalled";break;}
    }
    const auto endMetrics=metrics(current.field,data.weights,target);if(score(current)<bestScore)best=speed;
    const Vector optimized=timing(best,lens,t0);Plan candidate=original;for(int k=0;k<optimized.size();++k)candidate.times[k+1]=candidate.times[k]+optimized[k];
    Json info={{"implementation","native_cpp_sparse_gaussian_heat_history_cv_adjoint_projected_lbfgs"},{"training_before",initialMetrics},{"training_after",metrics(evaluate(data,optimized,cfg,target,false,ctx).field,data.weights,target)},
        {"objective","continuous_CV_and_spatial_uniformity_with_spread_guard"},{"local_uniformity_weight",o.localUniformityWeight},{"spread_penalty",o.spreadPenalty},{"training_neighbor_pairs",data.pairs.size()},{"critical_vertices",o.criticalVertices.size()},{"termination_reason",termination},{"training_surface_samples",data.positions.size()},{"training_exposure_samples",data.samples.size()},{"iterations",completed},{"optimization_reference_mean_um",target}};
    return finish(mesh,original,candidate,cfg,o,ctx,std::move(info));
}
Result compare(const Surface& mesh,const Plan& original,const Plan& candidate,const Parameters& cfg,const Options& o,const Context& ctx) {
    validate(original,o);validate(candidate,o);if(original.poses.size()!=candidate.poses.size())throw std::runtime_error("Comparison geometry count changed.");
    return finish(mesh,original,candidate,cfg,o,ctx,{{"comparison_recomputed",true}});
}
bool numericalRegression() {
    std::atomic_bool cancelled{false};Context ctx{cancelled,{}};Data d;d.positions.resize(2);d.weights={.4,.6};
    d.samples={{0,.25,.5,{}},{0,.75,.5,{}},{1,.5,1.,{}}};d.influence={{{0,.1,true},{1,.2,false},{2,.3,true}},{{0,.05,true},{2,.1,true}}};
    auto cfg=defaultParameters();Vector t(2);t<<.2,.3;auto e=evaluate(d,t,cfg,20,true,ctx);
    for(int k=0;k<2;++k){Vector a=t,b=t;a[k]+=1e-6;b[k]-=1e-6;const double numeric=(evaluate(d,a,cfg,20,false,ctx).objective-evaluate(d,b,cfg,20,false,ctx).objective)/2e-6;if(std::abs(numeric-e.gradient[k])>1e-5*std::max(1.,std::abs(numeric)))return false;}
    for(double history:{0.,1.}) {
        cfg[17]=history;const auto cv=evaluateCv(d,t,cfg,true,ctx);
        for(int k=0;k<2;++k){Vector a=t,b=t;a[k]+=1e-6;b[k]-=1e-6;const double numeric=(evaluateCv(d,a,cfg,false,ctx).objective-evaluateCv(d,b,cfg,false,ctx).objective)/2e-6;if(std::abs(numeric-cv.gradient[k])>1e-5*std::max(1.,std::abs(numeric)))return false;}
    }
    d.pairs={{0,1}};
    Options spreadOptions;spreadOptions.maximumThicknessSpread=2.;spreadOptions.maximumCvPercent=5.;
    for(double history:{0.,1.}) {
        cfg[17]=history;const auto e=evaluateUniformity(d,t,cfg,spreadOptions,true,ctx);
        for(int k=0;k<2;++k){Vector a=t,b=t;a[k]+=1e-6;b[k]-=1e-6;const double numeric=(evaluateUniformity(d,a,cfg,spreadOptions,false,ctx).objective-evaluateUniformity(d,b,cfg,spreadOptions,false,ctx).objective)/2e-6;if(std::abs(numeric-e.gradient[k])>2e-5*std::max(1.,std::abs(numeric)))return false;}
    }
    // A thin stripe is still penalized when population CV is already below 5%.
    Data stripe;stripe.positions.resize(5);stripe.weights=std::vector<double>(5,.2);
    stripe.pairs={{0,1},{1,2},{2,3},{3,4}};
    stripe.samples={{0,.5,1,{}},{1,.5,1,{}}};
    stripe.influence={{{0,.004,true}},{{0,.004,true}},{{1,.0038,true}},{{0,.004,true}},{{0,.004,true}}};
    cfg=defaultParameters();cfg[17]=0;Vector one(2);one<<1,1;
    Options uniform;uniform.maximumThicknessSpread=2.;
    const auto beforeStripe=evaluateUniformity(stripe,one,cfg,uniform,true,ctx);
    const auto stripeMetrics=metrics(beforeStripe.field,stripe.weights,4);
    if(stripeMetrics["cv_percent"].get<double>()>=5||beforeStripe.gradient[1]>=0)return false;
    Vector slower=one;slower[1]=1.03;
    if(evaluateUniformity(stripe,slower,cfg,uniform,false,ctx).objective>=beforeStripe.objective)return false;
    for(int k=0;k<2;++k){Vector a=one,b=one;a[k]+=1e-6;b[k]-=1e-6;const double numeric=(evaluateUniformity(stripe,a,cfg,uniform,false,ctx).objective-evaluateUniformity(stripe,b,cfg,uniform,false,ctx).objective)/2e-6;if(std::abs(numeric-beforeStripe.gradient[k])>1e-7)return false;}
    uniform.maximumThicknessSpread=0;const auto noSpread=evaluateUniformity(stripe,one,cfg,uniform,true,ctx);
    if(noSpread.gradient[1]>=0)return false;
    // Nearby opposing walls must not be smoothed together through their gap.
    Surface walls;walls.triangles={{{Vec{0,0,0},Vec{2,0,0},Vec{0,2,0}}}};
    walls.positions={{0,0,0},{1,0,0},{0,0,.1},{1,0,.1}};
    walls.normals={{0,0,1},{0,0,1},{0,0,-1},{0,0,-1}};
    auto wallMetric=localUniformityMetrics(walls,{4,4,8,8},uniform,ctx);
    if(wallMetric["local_neighbor_pairs"].get<int>()!=2||wallMetric["local_neighbor_rms_um"].get<double>()!=0)return false;
    walls.positions={{0,0,0},{1,0,0},{2,0,0},{3,0,0}};
    walls.normals=std::vector<Vec>(4,Vec{0,0,1});std::vector<size_t> anomalies;
    const auto uneven=localUniformityMetrics(walls,{4,4,3,4},uniform,ctx,&anomalies);
    if(uneven["local_neighbor_rms_um"].get<double>()<=0||anomalies.empty())return false;
    cfg=defaultParameters();
    // Compare the sparse time/history evaluator against the existing native
    // predictor, including elapsed-time cooling across noncontributing samples.
    Data fixture;fixture.positions={{0,0,0},{1,0,0}};fixture.normals={{0,0,1},{0,0,1}};fixture.weights={.5,.5};
    fixture.samples={{0,.25,.5,{0,0,120,0,0,-1,1,0,0,0,-1,0,0,0}},
        {0,.75,.5,{50,0,120,0,0,-1,1,0,0,0,-1,0,0,0}},
        {1,.5,1.,{0,0,120,0,0,-1,1,0,0,0,-1,0,0,0}}};
    std::vector<std::array<double,14>> packed;for(const auto& sample:fixture.samples)packed.push_back(sample.data);
    fixture.influence=native_gaussian::buildInfluences(nullptr,0,fixture.positions[0].data(),fixture.normals[0].data(),2,packed[0].data(),3,cfg.data(),1,cancelled,{});
    for(double history:{0.,1.}) {
        cfg[17]=history;const auto actual=evaluate(fixture,t,cfg,1,false,ctx);
        for(size_t i=0;i<packed.size();++i){const auto& sample=fixture.samples[i];packed[i][12]=(sample.edge?t[0]:0)+sample.fraction*t[sample.edge];packed[i][13]=sample.weight*t[sample.edge];}
        double tau[2]{0,0},last[2]{0,0};float predicted[2];int checkpoint=3;
        predict_row(nullptr,0,fixture.positions[0].data(),fixture.normals[0].data(),2,packed[0].data(),3,&checkpoint,1,cfg.data(),tau,last,predicted,1);
        for(int i=0;i<2;++i)if(std::abs(actual.field[i]-1000*predicted[i])>1e-4)return false;
    }
    // A centerline reference-distance/reference-angle calibration has the
    // configured amplitude after reference exposure (apart from fitted offsets).
    cfg[17]=0;const double cp=std::cos(cfg[1]),sp=std::sin(cfg[1]);
    const double gx=(-cp*cfg[2]-sp*cfg[3])/cfg[4],gy=(sp*cfg[2]-cp*cfg[3])/cfg[5];
    if(std::abs(fixture.influence[0][0].rate*cfg[8]-cfg[0]*std::exp(-.5*(gx*gx+gy*gy)))>1e-12)return false;
    Options o;Vector lens(3);lens<<100,100,100;Vector log(3);log<<std::log(100.),std::log(1500.),std::log(400.);auto projected=project(log,o,lens);
    for(int k=0;k<3;++k){const double v=std::exp(projected[k]);if(v<300-1e-9||v>700+1e-9)return false;if(k&&std::abs(projected[k]-projected[k-1])>std::log(o.maximumNeighborRatio)+1e-9)return false;}
    // The domain must retain duplicate analysis vertices and supplied normals,
    // rather than silently returning to area-weighted face sampling.
    Surface mesh;mesh.triangles.push_back({Vec{0,0,0},Vec{1,0,0},Vec{0,1,0}});
    mesh.positions={{0,0,0},{0,0,0},{1,0,0},{0,1,0}};mesh.normals={{0,0,1},{0,0,1},{0,1,0},{0,0,1}};
    Plan path;path.poses={Eigen::Isometry3d::Identity(),Eigen::Isometry3d::Identity()};path.poses[0].translation().z()=120;path.poses[1].translation()=Eigen::Vector3d(1,0,120);path.times={0,.01};path.spray={true,true};
    o.trainingSamples=64;const auto vertices=build(mesh,path,cfg,o,false,ctx,0,0);
    for(size_t k=0;k<vertices.positions.size();++k){const size_t index=size_t((k+.5)*mesh.positions.size()/64);if(vertices.positions[k]!=mesh.positions[index]||vertices.normals[k]!=mesh.normals[index])return false;}
    o.criticalVertices={3};const auto critical=build(mesh,path,cfg,o,false,ctx,0,0);
    if(critical.positions.size()!=65||critical.positions.back()!=mesh.positions[3]||critical.weights.back()!=0)return false;
    if(std::abs(std::accumulate(critical.weights.begin(),critical.weights.end(),0.)-1)>1e-12)return false;
    return true;
}
}
