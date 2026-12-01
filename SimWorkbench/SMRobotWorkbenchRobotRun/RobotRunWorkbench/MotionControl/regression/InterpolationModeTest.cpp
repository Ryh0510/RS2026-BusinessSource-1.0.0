#include <NativePlanning/ProjectMotionPlanning/ProgramDemoTrajectory.h>
#include <NativePlanning/MotionPlanningCore/CntTrajectorySurrogate.h>
#include "NativeRunWidget.h"
#include <QApplication>
#include <QComboBox>
#include <QCheckBox>
#include <QFile>
#include <QJsonDocument>
#include <QJsonArray>
#include <iostream>
#include <stdexcept>
using namespace rws_native_program;
void require(bool value,const char* message) {if(!value)throw std::runtime_error(message);std::cout<<"PASS "<<message<<std::endl;}
int main(int argc,char** argv) {
    QApplication app(argc,argv);
    try {
        std::vector<ProgramDemoMove> m(7);
        const std::array<Eigen::Vector3d,7> xyz{{{0,0,0},{.14,0,0},{.14,.005,0},{0,.005,0},{0,.012,.002},{.14,.012,.002},{.14,.02,.002}}};
        for(int i=0;i<7;++i) {m[i].pose.translation()=xyz[i];m[i].fine=false;m[i].cnt=100;m[i].speed=500;m[i].target=2018+i;}
        std::size_t corners=0;ProgramDemoCalibration report;
        auto sample=[&](ProgramDemoInterpolation mode){return ProgramDemoTrajectory::sample(m,30,corners,{},&report,{},mode);};
        const auto line=sample(ProgramDemoInterpolation::Linear);
        require(corners==0 && report.appliedWindows==0,"straight mode bypasses all CNT models");
        for(const auto& s:line) {
            const auto i=s.move;if(!i)continue;const Eigen::Vector3d d=xyz[i]-xyz[i-1],v=s.point.tcpPose.translation()-xyz[i-1];
            require(d.cross(v).norm()<1e-13,"straight sample stays on its programmed segment");
        }
        for(auto& v:m){v.cnt=55;v.target+=987;}
        const auto line2=sample(ProgramDemoInterpolation::Linear);require(line.size()==line2.size(),"CNT metadata does not change straight sample count");
        for(std::size_t i=0;i<line.size();++i)require(line[i].point.tcpPose.matrix().isApprox(line2[i].point.tcpPose.matrix(),1e-13),"straight geometry independent of CNT");
        const auto cnt=sample(ProgramDemoInterpolation::LocalBezierCnt);
        require(corners==5 && report.appliedWindows==0 && report.matchedWindows==0,"all corners use local Bezier without four-point or V3 patches");
        for(auto& v:m)v.target=-1;
        const auto ids=sample(ProgramDemoInterpolation::LocalBezierCnt);
        require(ids.size()==cnt.size(),"IDs do not select model coverage");
        for(std::size_t i=0;i<cnt.size();++i)require(cnt[i].point.tcpPose.matrix().isApprox(ids[i].point.tcpPose.matrix(),1e-13),"CNT geometry independent of target IDs");
        const auto original=m;
        Eigen::Isometry3d transform=Eigen::Isometry3d::Identity();transform.translate(Eigen::Vector3d(.7,-.2,.5));transform.rotate(Eigen::AngleAxisd(.8,Eigen::Vector3d(1,2,3).normalized()));
        for(auto& v:m)v.pose=transform*v.pose;
        const auto placed=sample(ProgramDemoInterpolation::LocalBezierCnt);
        require(placed.size()==cnt.size(),"placement preserves sample count");
        for(std::size_t i=0;i<cnt.size();++i)require(placed[i].point.tcpPose.matrix().isApprox(transform.matrix()*cnt[i].point.tcpPose.matrix(),1e-9),"USER placement changes frame once");
        m=original;m[3].fine=true;
        const auto fine=sample(ProgramDemoInterpolation::LocalBezierCnt);bool exact=false;
        for(const auto& s:fine)if((s.point.tcpPose.translation()-m[3].pose.translation()).norm()<1e-12)exact=true;
        require(exact,"FINE is an exact boundary with no cross-boundary model patch");
        m[3].fine=false;m[3].cnt=0;const auto zero=sample(ProgramDemoInterpolation::LocalBezierCnt);exact=false;
        for(const auto& s:zero)if((s.point.tcpPose.translation()-m[3].pose.translation()).norm()<1e-12)exact=true;
        require(exact,"CNT0 is an exact boundary");
        m=original;m.resize(3);const auto three=sample(ProgramDemoInterpolation::LocalBezierCnt);
        require(corners==1 && report.extendedPatches==0 && report.appliedWindows==0 && three.back().point.tcpPose.matrix().isApprox(m.back().pose.matrix(),1e-12),"isolated corner uses local Bezier with no model patch and an exact endpoint");
        // Independent geometric oracle for the restored right-angle Bezier.
        std::vector<ProgramDemoMove> right(3);
        right[1].pose.translation()=Eigen::Vector3d(.2,0,0);
        right[2].pose.translation()=Eigen::Vector3d(.2,.2,0);
        for(auto& v:right){v.speed=500;v.cnt=100;v.fine=false;}
        auto restored=[&](){return ProgramDemoTrajectory::sample(right,60,corners,{},&report,{},ProgramDemoInterpolation::LocalBezierCnt);};
        using rws_native_planning::CntTrajectorySurrogate;
        const auto fitted=CntTrajectorySurrogate::sample(500,100,501),baseline=CntTrajectorySurrogate::sample(500,0,501);
        const Eigen::Vector3d center(1394.7999267578125,1358.1983642578125,360.7569274902344);
        const std::array<Eigen::Vector3d,8> controls{{{0,0,0},{-100,-60,0},{100,-60,0},{-100,0,0},{100,0,0},{-100,60,0},{100,60,0},{0,0,0}}};
        std::vector<double> scales;
        for(int j=1;j<7;++j){
            double dc=1e10,d0=1e10;
            for(std::size_t n=0;n<fitted.size();++n){
                dc=std::min(dc,(Eigen::Vector3d(fitted[n].worldMm.data())-center-controls[j]).norm());
                d0=std::min(d0,(Eigen::Vector3d(baseline[n].worldMm.data())-center-controls[j]).norm());
            }
            const double tau=((controls[j+1]-controls[j]).normalized()-(controls[j]-controls[j-1]).normalized()).norm();
            scales.push_back(4*std::max(0.,dc-d0)/tau*.001);
        }
        std::sort(scales.begin(),scales.end());
        const double radius=std::min(scales[scales.size()/2],.09);
        require(radius>0,"reference scale is nonzero and converted from mm once");
        const auto curved=restored();bool hasCurve=false;
        for(const auto& s:curved){
            const auto p=s.point.tcpPose.translation();
            if(p.x()>.2-radius+1e-10 && p.y()<radius-1e-10 && p.y()>1e-10){
                const double u=std::sqrt(p.y()/radius);
                require(std::abs(p.x()-(.2-radius*(1-u)*(1-u)))<1e-11,"CNT position follows the requested quadratic Bezier");hasCurve=true;
            }
        }
        require(hasCurve,"quadratic corner contains sampled interior points");
        for(auto& v:right){v.pose.translation()*=10;v.speed=100;v.cnt=25;}
        restored();const double slowTrim=report.localCorners.at(0).actualTrim;
        for(auto& v:right)v.speed=500;
        restored();const double fastTrim=report.localCorners.at(0).actualTrim;
        require(fastTrim>slowTrim,"instruction speed regenerates an uncapped transition using the original model");
        for(auto& v:right)v.cnt=100;
        restored();require(report.localCorners.at(0).actualTrim>fastTrim,"instruction CNT regenerates an uncapped transition");
        for(auto& v:right)v.speed=2000;
        const auto atLimit=restored();const double limitedDuration=atLimit.back().point.time;
        const double limitedTrim=report.localCorners.at(0).actualTrim;
        for(auto& v:right)v.speed=4000;
        const auto aboveLimit=restored();
        require(report.referenceSpeedClamped==1 && std::abs(report.localCorners.at(0).actualTrim-limitedTrim)<1e-12,
            "reference speed clamps at 2000 without changing the scale");
        require(aboveLimit.back().point.time<limitedDuration,"original instruction speed still controls estimated time above reference clamp");
        for(auto& v:right){v.speed=500;v.cnt=100;}
        right[1].pose.translation()=Eigen::Vector3d(.2,0,0);right[2].pose.translation()=Eigen::Vector3d(.2,.0001,0);
        const auto shortCurve=restored();double farthestY=0;
        for(const auto& s:shortCurve)if(s.move==1)farthestY=std::max(farthestY,s.point.tcpPose.translation().y());
        require(corners==1 && std::abs(farthestY-.45*.0001)<1e-12,"top short segment caps the exit trim at 45 percent");
        require(report.localCorners.size()==1 && report.localCorners[0].lengthLimited &&
            std::abs(report.localCorners[0].actualTrim-.45*.0001)<1e-12,
            "short-segment cap is reported without changing the requested model scale");
        right[2].pose.translation()=Eigen::Vector3d(.4,0,0);restored();require(corners==0,"collinear controls have no transition");
        right[2].pose.translation()=Eigen::Vector3d(0,0,0);restored();require(corners==0,"reversing controls have no transition");
        right[2].pose.translation()=Eigen::Vector3d(0,.000001,0);restored();require(corners==0,"near reversing controls have no transition");
        right[1].pose=right[0].pose;restored();require(corners==0,"duplicate controls do not create a transition");
        right[1].pose.translation()=Eigen::Vector3d(.2,0,0);right[2].pose.translation()=Eigen::Vector3d(.2,.2,0);
        right[2].motion='J';const auto joint=restored();require(corners==0 && joint.back().jointArrival,"J arrival retains joint semantics");
        right[2].motion='L';right[1].motion='J';restored();require(corners==0,"J to L boundary is not rounded");
        require(std::string(ProgramDemoTrajectory::localCntAlgorithmVersion())=="surrogate-setback-quadratic-bezier-v2","restored algorithm has an explicit cache identity");
        bool cancelled=false;try{ProgramDemoTrajectory::sample(m,30,corners,[]{return true;},&report,{},ProgramDemoInterpolation::LocalBezierCnt);}catch(...){cancelled=true;}
        require(cancelled,"CNT generation observes cancellation");
        NativeRunWidget widget;auto* combo=widget.findChild<QComboBox*>("nativeRobotRunInterpolationMode");auto* trace=widget.findChild<QCheckBox*>("nativeRobotRunTcpTrace");
        require(combo && trace && combo->currentData()=="CNTv2" && combo->findData("CNTv1")>=0,
            "native dropdown next to TCP offers CNTv1 and defaults to CNTv2");
        int modeChanges=0;QObject::connect(&widget,&NativeRunWidget::trajectoryInterpolationChanged,[&](){++modeChanges;});
        trace->setChecked(true);require(modeChanges==0,"TCP visibility does not change interpolation");
        widget.setTrajectoryPlaybackState(true,false,false,false);require(!combo->isEnabled(),"mode disabled during preparation");
        widget.setTrajectoryPlaybackState(false,true,false,true);require(!combo->isEnabled(),"mode disabled during playback");
        widget.setTrajectoryPlaybackState(false,false,true,true);require(!combo->isEnabled(),"mode disabled while paused");
        widget.setTrajectoryPlaybackState(false,false,false,true);combo->setCurrentIndex(0);
        require(modeChanges==1 && widget.trajectoryInterpolation()=="linear" && trace->isChecked(),"idle mode selection leaves TCP checkbox independent");
        std::cout<<"ALL_INTERPOLATION_CHECKS_PASSED"<<std::endl;return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
}
