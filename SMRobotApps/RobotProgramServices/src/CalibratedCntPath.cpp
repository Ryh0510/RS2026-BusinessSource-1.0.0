#include <NativePlanning/ProjectMotionPlanning/CalibratedCntPath.h>
#include <QDataStream>
#include <QCoreApplication>
#include <QCryptographicHash>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QtEndian>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace rws_native_program {
namespace {
constexpr double pi=3.14159265358979323846;
constexpr std::size_t budget=500000;
constexpr const char* hash="a5360a2c1b8a160b00582104604d425b1f709e5bdd19616abf444d15103ae3b5";
struct Node { std::vector<double> speeds,q,slopes; };
struct Window { std::vector<ProgramDemoMove> controls; std::vector<Node> nodes; };
Eigen::Isometry3d frame(const QJsonArray& a) {
    if(a.size()!=6)throw std::runtime_error("Invalid CNT calibration frame");
    Eigen::Isometry3d p=Eigen::Isometry3d::Identity();
    p.translation()=Eigen::Vector3d(a[0].toDouble(),a[1].toDouble(),a[2].toDouble())*.001;
    p.linear()=(Eigen::AngleAxisd(a[5].toDouble()*pi/180,Eigen::Vector3d::UnitZ())*
        Eigen::AngleAxisd(a[4].toDouble()*pi/180,Eigen::Vector3d::UnitY())*
        Eigen::AngleAxisd(a[3].toDouble()*pi/180,Eigen::Vector3d::UnitX())).toRotationMatrix();
    return p;
}
struct Data {
    std::size_t grid=0;
    std::vector<double> cnts;
    std::vector<Window> windows;
    Eigen::Isometry3d baseFromUf,flangeFromTool;
    Data() {
        QFile file(QCoreApplication::applicationDirPath()+"/data/cnt/calibrated_cnt_v3.bin");
        if(!file.open(QIODevice::ReadOnly))throw std::runtime_error("Missing data/cnt/calibrated_cnt_v3.bin");
        const auto compressed=file.readAll();
        if(QCryptographicHash::hash(compressed,QCryptographicHash::Sha256).toHex()!=
            "6e6a5353769bfeb8ee75adabb92975b039f35900502c9be66f3a690487b3d903")
            throw std::runtime_error("CNT V3 calibration file hash mismatch");
        const auto bytes=qUncompress(compressed);
        if(bytes.size()<12 || std::memcmp(bytes.constData(),"RWSCNT3\0",8))throw std::runtime_error("Invalid CNT V3 resource");
        const auto length=qFromLittleEndian<quint32>(reinterpret_cast<const uchar*>(bytes.constData()+8));
        if(length>quint32(bytes.size()-12))throw std::runtime_error("Truncated CNT V3 resource");
        const auto meta=QJsonDocument::fromJson(bytes.mid(12,int(length))).object();
        if(meta["version"].toInt()!=3 || meta["sha256"].toString()!=hash || meta["grid"].toInt()!=3001)
            throw std::runtime_error("Unexpected CNT calibration version/hash");
        grid=3001;for(const auto& c:meta["cnts"].toArray())cnts.push_back(c.toDouble());
        baseFromUf=frame(meta["user_frame"].toArray());flangeFromTool=frame(meta["tool"].toArray());
        QDataStream stream(bytes.mid(12+int(length)));stream.setByteOrder(QDataStream::LittleEndian);
        stream.setFloatingPointPrecision(QDataStream::DoublePrecision);
        for(const auto& value:meta["windows"].toArray()) {
            const auto w=value.toObject();Window window;int target=w["source_start"].toInt();
            for(const auto& p:w["controls"].toArray()) {
                ProgramDemoMove move;move.pose=frame(p.toArray());move.target=target++;
                window.controls.push_back(move);
            }
            if(window.controls.size()!=17)throw std::runtime_error("Unexpected CNT control count");
            for(const auto& value:w["nodes"].toArray()) {
                Node node;for(const auto& speed:value.toObject()["speeds"].toArray())node.speeds.push_back(speed.toDouble());
                if(node.speeds.size()<2 || node.speeds.size()>32)throw std::runtime_error("Invalid CNT speed knots");
                for(auto* array:{&node.q,&node.slopes}) {
                    array->resize(node.speeds.size()*grid*6);
                    for(auto& x:*array) {stream>>x;if(!std::isfinite(x))throw std::runtime_error("Nonfinite CNT data");}
                }
                window.nodes.push_back(std::move(node));
            }
            if(window.nodes.size()!=cnts.size())throw std::runtime_error("Unexpected CNT node count");
            windows.push_back(std::move(window));
        }
        if(stream.status()!=QDataStream::Ok || !stream.atEnd() || windows.size()!=3 || cnts.size()!=5)
            throw std::runtime_error("Truncated/trailing CNT calibration data");
    }
};
const Data& data() {static const Data value;return value;}
void cancel(const std::function<bool()>& f) {if(f && f())throw std::runtime_error("Program preparation cancelled");}
Eigen::Isometry3d forward(const std::array<double,6>& controller) {
    auto q=controller;q[2]+=q[1];
    const std::array<Eigen::Vector3d,6> centers{{{0,0,0},{.150,0,0},{.150,0,.870},{.150,0,1.040},{1.166,0,1.040},{1.166,0,1.040}}};
    const std::array<Eigen::Vector3d,6> axes{{{0,0,1},{0,1,0},{0,-1,0},{-1,0,0},{0,-1,0},{-1,0,0}}};
    Eigen::Isometry3d t=Eigen::Isometry3d::Identity();
    for(std::size_t j=0;j<6;++j) {
        Eigen::Isometry3d step=Eigen::Isometry3d::Identity();step.linear()=Eigen::AngleAxisd(q[j],axes[j]).toRotationMatrix();
        step.translation()=centers[j]-step.linear()*centers[j];t=t*step;
    }
    t.translate(Eigen::Vector3d(1.341,0,1.040));
    t.rotate(Eigen::AngleAxisd(-pi/2,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(pi,Eigen::Vector3d::UnitX()));
    return data().baseFromUf.inverse()*t*data().flangeFromTool;
}
double evaluate(const Node& n,std::size_t column,double speed) {
    if(!std::isfinite(speed) || speed<n.speeds.front()-1e-7 || speed>n.speeds.back()+1e-7)
        throw std::invalid_argument("Speed outside available calibration knots");
    const auto it=std::upper_bound(n.speeds.begin(),n.speeds.end(),speed);
    const auto k=std::min<std::size_t>(n.speeds.size()-2,it==n.speeds.begin()?0:std::size_t(it-n.speeds.begin()-1));
    const double x=std::log(speed),a=std::log(n.speeds[k]),h=std::log(n.speeds[k+1])-a,t=(x-a)/h;
    const auto stride=data().grid*6,i=k*stride+column,j=i+stride;
    return (2*t*t*t-3*t*t+1)*n.q[i]+(t*t*t-2*t*t+t)*h*n.slopes[i]+
        (-2*t*t*t+3*t*t)*n.q[j]+(t*t*t-t*t)*h*n.slopes[j];
}
bool near(const Eigen::Isometry3d& a,const Eigen::Isometry3d& b,double position,double angle) {
    return (a.translation()-b.translation()).norm()<=position &&
        Eigen::Quaterniond(a.rotation()).angularDistance(Eigen::Quaterniond(b.rotation()))<=angle;
}
Eigen::Isometry3d blend(const Eigen::Isometry3d& a,const Eigen::Isometry3d& b,double t) {
    Eigen::Isometry3d out=Eigen::Isometry3d::Identity();out.translation()=(1-t)*a.translation()+t*b.translation();
    out.linear()=Eigen::Quaterniond(a.rotation()).slerp(t,Eigen::Quaterniond(b.rotation())).toRotationMatrix();return out;
}
}
const char* CalibratedCntPath::modelHash() {return hash;}
std::vector<ProgramDemoMove> CalibratedCntPath::controls(std::size_t index,double speed,double cnt) {
    auto moves=data().windows.at(index).controls;
    for(auto& move:moves){move.speed=speed;move.cnt=cnt;move.fine=false;}
    moves.front().fine=moves.back().fine=true;return moves;
}
CalibratedCntPath::Prediction CalibratedCntPath::predict(std::size_t index,double speed,double cnt) {
    const auto& d=data();const auto& w=d.windows.at(index);
    if(!std::isfinite(cnt) || cnt<50 || cnt>100 || !std::isfinite(speed) || speed<250 || speed>2000)
        throw std::invalid_argument("Outside CNT V3 calibration domain");
    auto it=std::lower_bound(d.cnts.begin(),d.cnts.end(),cnt);
    std::size_t b=std::size_t(it-d.cnts.begin()),a=b;double weight=0;
    if(*it!=cnt){a=b-1;weight=(cnt-d.cnts[a])/(d.cnts[b]-d.cnts[a]);}
    Prediction out;out.joints.resize(d.grid);out.poses.reserve(d.grid);
    for(std::size_t i=0;i<d.grid;++i) {
        for(std::size_t j=0;j<6;++j) {
            const double qa=evaluate(w.nodes[a],i*6+j,speed);
            const double qb=b==a?qa:evaluate(w.nodes[b],i*6+j,speed);
            out.joints[i][j]=((1-weight)*qa+weight*qb)*pi/180;
        }
        out.poses.push_back(forward(out.joints[i]));
    }
    return out;
}
void CalibratedCntPath::apply(const std::vector<ProgramDemoMove>& moves,
    std::vector<ProgramDemoSample>& samples,ProgramDemoCalibration& report,
    const std::function<bool()>& cancelled,
    const std::function<Eigen::Isometry3d(const std::vector<double>&)>& actualFk) {
    if(moves.size()<17)return;
    const auto& d=data();
    for(std::size_t start=0;start+17<=moves.size();++start) {
        cancel(cancelled);
        for(std::size_t window=0;window<d.windows.size();++window) {
            const auto& ref=d.windows[window].controls;
            if(moves[start].target!=ref.front().target)continue;
            const Eigen::Isometry3d alignment=moves[start].pose*ref.front().pose.inverse();
            const double speed=moves[start+1].speed,cnt=moves[start+1].cnt;
            bool match=true;
            for(std::size_t j=0;j<17 && match;++j) {
                const auto& m=moves[start+j];
                match=m.target==ref[j].target && near(m.pose,alignment*ref[j].pose,1e-5,2e-4);
                if(j)match=match && m.motion=='L' && std::abs(m.speed-speed)<1e-8;
                if(j && j<16)match=match && !m.fine && std::abs(m.cnt-cnt)<1e-8;
                if(j==16 && !m.fine)match=match && std::abs(m.cnt-cnt)<1e-8;
            }
            if(!match)continue;
            ++report.matchedWindows;
            Prediction prediction;
            try {prediction=predict(window,speed,cnt);} catch(const std::invalid_argument&) {++report.outsideDomain;continue;}
            cancel(cancelled);
            for(auto& p:prediction.poses)p=alignment*p;
            // FK compares the actual scene robot, TCP, frame and coupling together.
            // Reject a transplanted path rather than assume a robot/tool name is enough.
            if(actualFk) {
                bool compatible=true;
                for(std::size_t i:{std::size_t(0),std::size_t(750),std::size_t(1500),std::size_t(2250),std::size_t(3000)}) {
                    cancel(cancelled);
                    const auto& q=prediction.joints[i];
                    compatible=compatible && near(actualFk(std::vector<double>(q.begin(),q.end())),prediction.poses[i],2e-5,2e-4);
                }
                if(!compatible){++report.incompatibleModel;continue;}
            }
            const std::size_t end=start+16;
            auto first=std::upper_bound(samples.begin(),samples.end(),start,[](auto m,const auto& s){return m<s.move;});
            if(first==samples.begin())continue;
            const std::size_t left=std::size_t(first-samples.begin()-1);
            auto last=std::lower_bound(samples.begin(),samples.end(),end,[](const auto& s,auto m){return s.move<m;});
            const std::size_t right=end+1==moves.size()?samples.size()-1:std::size_t(last-samples.begin()-1);
            if(right<=left)continue;
            const auto anchorA=samples[left],anchorB=samples[right];
            const auto nearest=[&](const auto& pose,std::size_t lo,std::size_t hi) {
                std::size_t best=lo;double distance=1e100;
                for(std::size_t i=lo;i<=hi;++i) {const double v=(pose.translation()-prediction.poses[i].translation()).squaredNorm();if(v<distance){distance=v;best=i;}}
                return best;
            };
            const auto lo=nearest(anchorA.point.tcpPose,0,450),hi=nearest(anchorB.point.tcpPose,2250,3000);
            if(hi<=lo || !near(anchorA.point.tcpPose,prediction.poses[lo],.003,.01) ||
                !near(anchorB.point.tcpPose,prediction.poses[hi],.003,.01)) {++report.rejectedSeams;continue;}
            std::vector<double> arc(hi-lo+1,0);
            for(std::size_t i=lo+1;i<=hi;++i)arc[i-lo]=arc[i-lo-1]+(prediction.poses[i].translation()-prediction.poses[i-1].translation()).norm();
            if(arc.back()<1e-6) {++report.rejectedSeams;continue;}
            const double duration=std::max(1e-5,arc.back()/(speed*.001));
            const Eigen::Isometry3d correctionA=anchorA.point.tcpPose*prediction.poses[lo].inverse();
            const Eigen::Isometry3d correctionB=anchorB.point.tcpPose*prediction.poses[hi].inverse();
            std::vector<ProgramDemoSample> replacement;replacement.reserve(hi-lo+1);
            for(std::size_t i=lo;i<=hi;++i) {
                cancel(cancelled);
                const double distance=arc[i-lo],u=distance/arc.back();
                ProgramDemoSample s;s.point.tcpPose=prediction.poses[i];
                const auto ease=[](double x){x=std::clamp(x,0.0,1.0);return x*x*(3-2*x);};
                const double fade=std::min(.05,arc.back()*.2);
                if(distance<fade)s.point.tcpPose=blend(correctionA*s.point.tcpPose,s.point.tcpPose,ease(distance/fade));
                else if(arc.back()-distance<fade)s.point.tcpPose=blend(correctionB*s.point.tcpPose,s.point.tcpPose,ease((arc.back()-distance)/fade));
                s.move=std::min(anchorB.move,std::max(anchorA.move+1,
                    anchorA.move+std::size_t(u*double(anchorB.move-anchorA.move))));
                s.point.time=anchorA.point.time+u*duration;s.calibrated=true;replacement.push_back(std::move(s));
            }
            replacement.front()=anchorA;replacement.back()=anchorB;
            replacement.back().point.time=anchorA.point.time+duration;
            const double shift=anchorA.point.time+duration-anchorB.point.time;
            if(samples.size()-(right-left+1)+replacement.size()>budget)throw std::runtime_error("Calibrated CNT sample budget exceeded");
            for(std::size_t i=right+1;i<samples.size();++i)samples[i].point.time+=shift;
            samples.erase(samples.begin()+left,samples.begin()+right+1);
            samples.insert(samples.begin()+left,replacement.begin(),replacement.end());
            ++report.appliedWindows;report.calibratedSamples+=replacement.size();
            report.maxSeamCorrection=std::max({report.maxSeamCorrection,
                (anchorA.point.tcpPose.translation()-prediction.poses[lo].translation()).norm(),
                (anchorB.point.tcpPose.translation()-prediction.poses[hi].translation()).norm()});
            start=end;break;
        }
    }
}
}
