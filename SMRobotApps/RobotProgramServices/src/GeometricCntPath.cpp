#include <NativePlanning/ProjectMotionPlanning/GeometricCntPath.h>
#include <QCoreApplication>
#include <QCryptographicHash>
#include <QDataStream>
#include <QFile>
#include <QJsonDocument>
#include <QtEndian>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace rws_native_program {
namespace {
constexpr double pi=3.14159265358979323846;
constexpr std::size_t grid=501,budget=500000;
struct Data {
    std::size_t rows=0; double sigma=0;
    std::vector<double> x,alpha;
    Data() {
        QFile file(QCoreApplication::applicationDirPath()+"/data/cnt/geometric_cnt.bin");
        if(!file.open(QIODevice::ReadOnly))throw std::runtime_error("Missing data/cnt/geometric_cnt.bin");
        const auto compressed=file.readAll();
        if(QCryptographicHash::hash(compressed,QCryptographicHash::Sha256).toHex()!=
            "d925d7ecb05080181b389ce1458ba37100e9154fad44836d71ff647ce7472864")
            throw std::runtime_error("Geometric CNT model hash mismatch");
        const auto bytes=qUncompress(compressed);
        if(bytes.size()<12 || std::memcmp(bytes.constData(),"RWSCNTG1",8))throw std::runtime_error("Invalid geometric CNT asset");
        const auto n=qFromLittleEndian<quint32>(reinterpret_cast<const uchar*>(bytes.constData()+8));
        if(n>quint32(bytes.size()-12))throw std::runtime_error("Truncated geometric CNT header");
        const auto meta=QJsonDocument::fromJson(bytes.mid(12,int(n))).object();
        if(meta["version"].toInt()!=1 || meta["sha256"].toString()!=GeometricCntPath::modelHash() ||
            meta["rows"].toInt()!=120 || meta["grid"].toInt()!=501 || meta["features"].toInt()!=9)
            throw std::runtime_error("Unexpected geometric CNT model");
        rows=120;sigma=meta["sigma"].toDouble();
        if(!std::isfinite(sigma) || sigma<=0)throw std::runtime_error("Invalid CNT kernel scale");
        QDataStream stream(bytes.mid(12+int(n)));stream.setByteOrder(QDataStream::LittleEndian);
        stream.setFloatingPointPrecision(QDataStream::DoublePrecision);
        x.resize(rows*9);alpha.resize(rows*grid*3);
        for(auto* a:{&x,&alpha})for(auto& value:*a) {
            stream>>value;if(!std::isfinite(value))throw std::runtime_error("Nonfinite CNT coefficient");
        }
        if(stream.status()!=QDataStream::Ok || !stream.atEnd())throw std::runtime_error("Truncated CNT coefficients");
    }
};
void cancel(const std::function<bool()>& f) {if(f && f())throw std::runtime_error("Program preparation cancelled");}
Eigen::Isometry3d lerp(const Eigen::Isometry3d& a,const Eigen::Isometry3d& b,double t) {
    Eigen::Isometry3d p=Eigen::Isometry3d::Identity();
    p.translation()=(1-t)*a.translation()+t*b.translation();
    p.linear()=Eigen::Quaterniond(a.rotation()).slerp(t,Eigen::Quaterniond(b.rotation())).toRotationMatrix();return p;
}
Eigen::Vector3d at(const std::vector<Eigen::Vector3d>& r,double u) {
    const double x=std::clamp(u,0.0,1.0)*(grid-1);const auto k=std::min(grid-2,std::size_t(x));
    return (1-(x-k))*r[k]+(x-k)*r[k+1];
}
struct Patch {
    double start=0,end=0,first=0,last=0;
    std::vector<Eigen::Vector3d> a,b;
    std::vector<std::size_t> knots;
};
void retainKnots(Patch& patch,bool exact) {
    if(exact) {for(std::size_t n=1;n+1<grid;++n)patch.knots.push_back(n);return;}
    // Bound node reduction to 10 micrometres on each predicted polyline.
    // Straight dense LS controls must not multiply into millions of IK layers.
    std::vector<bool> keep(grid,false);keep.front()=keep.back()=true;
    std::vector<std::pair<std::size_t,std::size_t>> pending{{0,grid-1}};
    while(!pending.empty()) {
        const auto interval=pending.back();pending.pop_back();
        double worst=0;std::size_t selected=interval.first;
        for(auto* points:{&patch.a,&patch.b}) {
            const Eigen::Vector3d d=(*points)[interval.second]-(*points)[interval.first];
            for(std::size_t n=interval.first+1;n<interval.second;++n) {
                const Eigen::Vector3d delta=(*points)[n]-(*points)[interval.first];
                const double u=std::clamp(d.dot(delta)/std::max(1e-30,d.squaredNorm()),0.0,1.0);
                const double error=(delta-u*d).norm();
                if(error>worst){worst=error;selected=n;}
            }
        }
        if(worst>1e-5) {keep[selected]=true;pending.push_back({interval.first,selected});pending.push_back({selected,interval.second});}
    }
    for(std::size_t n=1;n+1<grid;++n)if(keep[n])patch.knots.push_back(n);
}
}
const char* GeometricCntPath::modelHash() {return "55a554e7423816ba4e3294927309a564192a1b7472a1b17506e563fa2889af04";}
std::vector<Eigen::Vector3d> GeometricCntPath::residual(
    const std::array<Eigen::Vector3d,4>& p,double speed,double cnt) {
    if(!std::isfinite(speed) || speed<=0 || !std::isfinite(cnt) || cnt<0 || cnt>100)
        throw std::runtime_error("Invalid geometric CNT speed/termination");
    std::array<Eigen::Vector3d,3> u;std::array<double,3> l;
    for(int i=0;i<3;++i) {l[i]=(p[i+1]-p[i]).norm();if(l[i]<1e-9)throw std::runtime_error("Degenerate CNT controls");u[i]=(p[i+1]-p[i])/l[i];}
    Eigen::Vector3d y=u[1]-u[0]*u[0].dot(u[1]);
    if(y.norm()<1e-9)y=u[2]-u[0]*u[0].dot(u[2]);
    std::vector<Eigen::Vector3d> out(grid,Eigen::Vector3d::Zero());
    if(cnt==0 || y.norm()<1e-9)return out; // Collinear motion needs no rounding.
    y.normalize();Eigen::Matrix3d basis;basis.col(0)=u[0];basis.col(1)=y;basis.col(2)=u[0].cross(y);
    const Eigen::Vector3d w=basis.transpose()*u[2];
    // CNT1..49 extends continuously from zero to the fitted CNT50 curve.
    // Speed outside 100..2000 uses the same kernel extrapolation, reported by caller.
    const double scale=std::min(1.0,cnt/50);
    const std::array<double,9> f{{std::log(speed/500)/1.1,(std::max(50.0,cnt)-100)/40,
        std::log(l[1]*1000/5)/2,std::acos(std::clamp(u[0].dot(u[1]),-1.0,1.0))/.8,
        std::acos(std::clamp(u[1].dot(u[2]),-1.0,1.0))/.8,w.z()/.5,
        std::log(l[0]*1000/140),std::log(l[2]*1000/140),w.y()/.7}};
    static const Data data;
    for(std::size_t row=0;row<data.rows;++row) {
        double d=0;for(int j=0;j<9;++j)d+=(f[j]-data.x[row*9+j])*(f[j]-data.x[row*9+j]);
        const double k=std::exp(-.5*d/(data.sigma*data.sigma))*scale*.001;
        for(std::size_t n=0;n<grid;++n) {
            const auto offset=(row*grid+n)*3;
            out[n]+=k*(basis*Eigen::Vector3d(data.alpha[offset],data.alpha[offset+1],data.alpha[offset+2]));
        }
    }
    out.front().setZero();out.back().setZero();return out;
}
std::vector<ProgramDemoSample> GeometricCntPath::sample(const std::vector<ProgramDemoMove>& moves,
    int fps,std::size_t& corners,ProgramDemoCalibration* report,const std::function<bool()>& cancelled) {
    if(moves.empty() || (fps!=30 && fps!=60))throw std::runtime_error("Invalid program/frame rate");
    ProgramDemoCalibration stats;corners=0;
    std::vector<ProgramDemoSample> out(1);out.front().point.tcpPose=moves.front().pose;out.front().jointArrival=moves.front().motion=='J';
    double time=0;
    std::size_t begin=0;
    while(begin+1<moves.size()) {
        cancel(cancelled);
        if(moves[begin+1].motion=='J') {
            ProgramDemoSample s;s.move=++begin;s.jointArrival=true;s.point.tcpPose=moves[begin].pose;
            s.point.time=(time+=1.0/fps);out.push_back(s);continue;
        }
        // FINE, CNT0, J and zero-length controls are hard boundaries. No patch crosses them.
        std::size_t end=begin+1;
        while(end+1<moves.size() && !moves[end].fine && moves[end].cnt>0 && moves[end+1].motion=='L' &&
            (moves[end].pose.translation()-moves[end-1].pose.translation()).norm()>1e-9 &&
            (moves[end+1].pose.translation()-moves[end].pose.translation()).norm()>1e-9)++end;
        std::vector<double> arc(end-begin+1,0);
        for(std::size_t j=begin+1;j<=end;++j)arc[j-begin]=arc[j-begin-1]+(moves[j].pose.translation()-moves[j-1].pose.translation()).norm();
        std::vector<Patch> patches;
        if(end-begin>=2) {
            for(std::size_t j=begin+1;j<end;++j) {
                const auto a=(moves[j].pose.translation()-moves[j-1].pose.translation()).normalized().eval();
                const auto b=(moves[j+1].pose.translation()-moves[j].pose.translation()).normalized().eval();
                if((a-b).norm()>1e-6)++corners;
            }
            const auto count=end-begin==2?1:end-begin-2;
            for(std::size_t k=0;k<count;++k) {
                cancel(cancelled);std::array<Eigen::Vector3d,4> p;
                for(int j=0;j<3;++j)p[j]=moves[begin+k+j].pose.translation();
                const bool synthetic=end-begin==2;
                p[3]=synthetic?(p[2]+(p[2]-p[1])).eval():moves[begin+k+3].pose.translation();
                Patch patch;patch.start=arc[k];patch.first=arc[k+1];patch.last=arc[k+2];
                patch.end=synthetic?arc.back()+(p[3]-p[2]).norm():arc[k+3];
                const auto& a=moves[begin+k+1];const auto& b=synthetic?a:moves[begin+k+2];
                patch.a=residual(p,a.speed,a.cnt);
                patch.b=(a.speed==b.speed && a.cnt==b.cnt)?patch.a:residual(p,b.speed,b.cnt);
                std::array<double,4> localArc{{0,0,0,0}};
                for(int q=1;q<4;++q)localArc[q]=localArc[q-1]+(p[q]-p[q-1]).norm();
                for(std::size_t n=0;n<grid;++n) {
                    const double s=localArc.back()*double(n)/(grid-1);
                    const auto it=std::upper_bound(localArc.begin(),localArc.end(),s);
                    const auto q=std::min<std::size_t>(2,std::size_t(it-localArc.begin()-1));
                    const double u=(s-localArc[q])/(localArc[q+1]-localArc[q]);
                    const Eigen::Vector3d nominal=(1-u)*p[q]+u*p[q+1];
                    patch.a[n]+=nominal;patch.b[n]+=nominal;
                }
                retainKnots(patch,end-begin==3 && a.speed==b.speed && a.cnt==b.cnt);
                ++stats.appliedWindows;
                if(synthetic)++stats.extendedPatches;
                if(a.speed<100 || a.speed>2000 || a.cnt<50 || b.speed<100 || b.speed>2000 || b.cnt<50)++stats.outsideDomain;
                patches.push_back(std::move(patch));
            }
        }
        for(std::size_t j=begin+1;j<=end;++j) {
            const auto& a=moves[j-1].pose;const auto& b=moves[j].pose;
            const double length=arc[j-begin]-arc[j-begin-1];
            const double angle=Eigen::Quaterniond(a.rotation()).angularDistance(Eigen::Quaterniond(b.rotation()));
            const double duration=std::max({1.0/fps,length/(moves[j].speed*.001),angle/(pi/2)});
            const auto n=std::size_t(std::max({1.0,std::ceil(duration*fps-1e-9),std::ceil(length/.002-1e-9),std::ceil(angle/(pi/180)-1e-9)}));
            if(n>budget || out.size()+n>budget)throw std::runtime_error("Program sample budget exceeded at segment "+std::to_string(j)+", accumulated="+std::to_string(out.size())+", segment="+std::to_string(n));
            std::vector<double> fractions;
            for(std::size_t i=1;i<=n;++i)fractions.push_back(double(i)/n);
            // Retain model bends, including bends near very short top segments.
            if(length>1e-12)for(const auto& patch:patches) {
              if(patch.end<=arc[j-begin-1] || patch.start>=arc[j-begin])continue;
              for(const auto k:patch.knots) {
                const double s=patch.start+(patch.end-patch.start)*double(k)/(grid-1);
                if(s>arc[j-begin-1]+1e-12 && s<arc[j-begin]-1e-12)fractions.push_back((s-arc[j-begin-1])/length);
              }
            }
            std::sort(fractions.begin(),fractions.end());
            fractions.erase(std::unique(fractions.begin(),fractions.end(),[](double a,double b){return std::abs(a-b)<1e-12;}),fractions.end());
            if(out.size()+fractions.size()>budget)throw std::runtime_error("Program model-node budget exceeded at segment "+std::to_string(j)+", accumulated="+std::to_string(out.size())+", segment="+std::to_string(fractions.size()));
            for(const double t:fractions) {
                cancel(cancelled);const double s=arc[j-begin-1]+length*t;
                const auto nominal=lerp(a,b,t);
                Eigen::Vector3d offset=Eigen::Vector3d::Zero();double weights=0;
                for(const auto& patch:patches)if(s>patch.start && s<patch.end) {
                    const double u=(s-patch.start)/(patch.end-patch.start);
                    const double weight=std::pow(std::sin(pi*u),2);
                    const double v=std::clamp((s-patch.first)/std::max(1e-15,patch.last-patch.first),0.0,1.0);
                    // Smoothly combine different adjacent speed/CNT settings, then overlap patches.
                    const double mix=v*v*(3-2*v);
                    offset+=weight*((1-mix)*at(patch.a,u)+mix*at(patch.b,u)-nominal.translation());weights+=weight;
                }
                if(weights>1e-20)offset/=weights;
                // A synthetic fourth control is context only; the real final pose stays exact.
                if(end-begin==2 && arc.back()>0) {
                    const double tail=std::clamp((arc.back()-s)/std::max(1e-15,arc.back()-arc[1]),0.0,1.0);
                    offset*=tail*tail*(3-2*tail);
                }
                if(j==end && t==1)offset.setZero();
                ProgramDemoSample sample;sample.move=j;sample.point.time=time+t*duration;
                sample.point.tcpPose=nominal;sample.point.tcpPose.translation()+=offset;
                sample.calibrated=!patches.empty();if(sample.calibrated)++stats.calibratedSamples;
                if(!sample.point.tcpPose.matrix().allFinite())throw std::runtime_error("Nonfinite geometric CNT prediction");
                out.push_back(std::move(sample));
            }
            time+=duration;
        }
        begin=end;
    }
    stats.matchedWindows=stats.appliedWindows;if(report)*report=stats;return out;
}
}
