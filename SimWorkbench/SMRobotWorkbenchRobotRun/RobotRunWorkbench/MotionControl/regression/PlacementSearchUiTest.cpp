#include "NativePlacementSearchDialog.h"
#include "NativeRunWidget.h"
#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerDocumentController.h"
#include "RobotQtViewerEventHub.h"
#include "RobotQtViewerOperationStatus.h"
#include "RobotQtViewerSelectionModel.h"
#include "RobotQtViewerViewportPreviewState.h"
#include "RobotQtViewerViewportPorts.h"
#include "UserCoordinateFrame.h"
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFontDatabase>
#include <QDir>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QPushButton>
#include <QTableWidget>
#include <QThread>
#include <iostream>
#include <stdexcept>

using namespace robot_qt_viewer;
using namespace rws_native_program;
void require(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
class PlacementViewport : public IRobotQtViewerMotionPlanningViewportPort,public IRobotQtViewerAssemblyViewportPort {
public:
    void setSprayDirectionNegativeZ(bool) override {}
    simulation_project::ProjectDocument live;
    std::vector<double> seed;
    bool failNext=false;
    int applications=0;
    QJsonObject userCoordinateFrameState() const override {
        for(const auto& e:live.extensions)if(e.key=="rws.user_frame")return QJsonDocument::fromJson(QByteArray::fromStdString(e.serializedPayload)).object();return {};
    }
    RobotForwardKinematics robotForwardKinematics(const QString&,const std::vector<std::string>&,bool) const override{return {};}
    double robotJointValue(const QString&,const QString& name,bool* ok) const override{const int i=name.mid(1).toInt();if(ok)*ok=i>=0 && i<int(seed.size());return seed.at(i);}
    void setRobotJointValue(const QString&,const QString&,double) override{}
    bool setRobotJointValues(const QString&,const std::vector<std::string>&,const std::vector<double>&) override{return true;}
    quint64 requestFramePresentation() override{return 1;}
    bool isFramePresented(quint64) const override{return true;}
    void setSprayRangeVisible(const QString&,bool) override{}
    void setEndEffectorTraceVisible(const QString&,bool) override{}
    void clearEndEffectorTrace() override{}
    void appendEndEffectorTraceSample() override{}
    SprayMeasurementResult sprayMeasurement(const QString&) const override{return {};}
    void setTrajectoryControlPointOverlay(const QString&,const std::vector<simulation_project::TransformDesc>&,bool,bool) override{}
    void clearTrajectoryControlPointOverlay(const QString&) override{}
    bool setActivePreviewRobotMount(const QString&) override{return true;}
    bool previewRobotMountTransform(const QString&,const simulation_project::TransformDesc&) override{return true;}
    bool previewMountedAttachmentTransform(const QString&,const simulation_project::TransformDesc&) override{return true;}
    bool previewAttachmentAsset(const simulation_project::AttachmentAssetDesc&) override{return true;}
    bool previewAttachmentBinding(const simulation_project::BindFramesRequest&) override{return true;}
    void clearAttachmentBindingPreview() override{}
    bool previewRobotMountLink(const QString&,const QString&) override{return true;}
    bool upsertPreviewRobotMount(const simulation_project::RobotMountDesc&) override{return true;}
    bool removePreviewRobotMount(const QString&) override{return true;}
    void previewRobotBaseTransform(const QString&,const simulation_project::TransformDesc&) override{}
    void previewSceneObjectTransform(const QString&,const simulation_project::TransformDesc&) override{}
    bool commitSceneObjectTransform(const QString&,const simulation_project::TransformDesc&) override{return true;}
    bool applyWorkpiecePlacementDocument(const simulation_project::ProjectDocument& doc) override {
        ++applications;if(failNext){failNext=false;return false;}live=doc;return true;
    }
    bool removeSceneObject(const QString&) override{return true;}
    bool previewObjectFrameTransform(const QString&,const QString&,const simulation_project::TransformDesc&) override{return true;}
    bool upsertPreviewObjectFrame(const QString&,const simulation_project::ObjectFrameDesc&) override{return true;}
    bool setActiveMountedAttachment(const QString&) override{return true;}
    void setToolFrameVisibility(const RobotQtViewerToolFrameVisibility&) override{}
    void setRobotMountFrameVisibility(bool,bool) override{}
    void setPinnedRobotMountFrames(const QStringList&) override{}
};
template<class T>T* control(QObject& parent,const char* name){auto* c=parent.findChild<T*>(name);require(c!=nullptr,name);return c;}
int main(int argc,char** argv) {std::cerr<<"UI: QApplication starting\n";QApplication app(argc,argv);std::cerr<<"UI: QApplication ready\n";try {
#ifdef Q_OS_WIN
    const int fontId=QFontDatabase::addApplicationFont(qEnvironmentVariable("WINDIR")+"/Fonts/msyh.ttc");
    if(fontId>=0)app.setFont(QFont(QFontDatabase::applicationFontFamilies(fontId).front(),10));
#endif
    simulation_project::ProjectDocument document;
    simulation_project::TransformDesc ref;ref.x=.2;changeUserCoordinateFrame(document,ref);
    simulation_project::ProjectSession session;session.setDocument(document,{},false,false);
    RobotQtViewerEventHub hub;RobotQtViewerDocumentController documents(session,hub);
    RobotQtViewerSelectionModel selection(hub);RobotQtViewerViewportPreviewState previewState(hub);RobotQtViewerOperationStatusStore status(hub);
    RobotQtViewerDocumentContext context(session,documents,selection,previewState,hub,status);
    PlacementSearchRequest request;request.document=document;request.robotId="synthetic";
    auto& model=request.coordinated;model.robotId=request.robotId;model.armJointCount=6;model.seed=std::vector<double>(7,0);model.seed[0]=.2;
    for(int i=0;i<7;++i){model.jointNames.push_back("q"+std::to_string(i));rws_native_planning::JointBound b;b.lower=-3;b.upper=3;model.bounds.push_back(b);}
    model.forward=[](const auto& q){rws_native_planning::CoordinatedFrames f;f.worldTcp.translation()=Eigen::Vector3d(q[0],q[1],q[2]);
        f.worldTcp.linear()=(Eigen::AngleAxisd(q[5],Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(q[4],Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(q[3],Eigen::Vector3d::UnitX())).toRotationMatrix();
        f.worldWorkpiece.translation().x()=.2;f.worldWorkpiece.linear()=Eigen::AngleAxisd(q[6],Eigen::Vector3d::UnitZ()).toRotationMatrix();return f;};
    request.referenceWorkpiece=model.forward(model.seed).worldWorkpiece;
    ProgramDemoMove move;move.speed=300;move.target=1;request.localMoves={move};move.target=2;request.localMoves.push_back(move);
    PlacementViewport view;view.live=document;view.seed=model.seed;context.setMotionPlanningViewport(&view);context.setAssemblyViewport(&view);
    std::cerr<<"UI: context ready\n";NativeRunWidget widget;std::cerr<<"UI: widget ready\n";
    require(control<QPushButton>(widget,"nativeRobotRunPlacementSearch")!=nullptr,"search button exposed in trajectory execution");
    QJsonObject record{{"frame","user"},{"library_id","test"},{"points",QJsonArray{}}};int invalidations=0;
    NativePlacementSearchDialog dialog(request,context,record,"rws.trajectory.test",[&]{++invalidations;});std::cerr<<"UI: dialog ready\n";dialog.show();QApplication::processEvents();
    control<QCheckBox>(dialog,"placementAllowRotation")->setChecked(false);
    for(int j=0;j<3;++j) {
        control<QDoubleSpinBox>(dialog,qPrintable(QString("placementMinimum%1").arg(j)))->setValue(j==0?50:0);
        control<QDoubleSpinBox>(dialog,qPrintable(QString("placementMaximum%1").arg(j)))->setValue(j==0?50:0);
    }
    auto* start=control<QPushButton>(dialog,"placementSearchStart");auto* results=control<QTableWidget>(dialog,"placementSearchResults");
    std::cerr<<"UI: starting search\n";start->click();QElapsedTimer timer;timer.start();
    while(!start->isEnabled() && timer.elapsed()<30000){QApplication::processEvents();QThread::msleep(5);}
    require(start->isEnabled() && results->rowCount()>0,"background coordinated search completes with full result");
    std::cerr<<"UI: result ready\n";
    require(!session.isDirty() && std::abs(userCoordinateFrame(context.document()).x-.2)<1e-8,"search does not mutate document");
    control<QPushButton>(dialog,"placementSearchPreview")->click();
    require(std::abs(userCoordinateFrame(view.live).x-.25)<1e-6,"preview moves live user frame");
    require(std::abs(userCoordinateFrame(context.document()).x-.2)<1e-8,"preview remains transient");
    control<QPushButton>(dialog,"placementSearchApply")->click();
    require(session.isDirty() && std::abs(userCoordinateFrame(context.document()).x-.25)<1e-6,"apply commits chosen user frame");
    require(invalidations>0,"apply invalidates previous playback");
    control<QPushButton>(dialog,"placementSearchRestore")->click();
    require(std::abs(userCoordinateFrame(context.document()).x-.2)<1e-8,"restore returns to original fixed reference");
    view.failNext=true;control<QPushButton>(dialog,"placementSearchApply")->click();
    require(std::abs(userCoordinateFrame(context.document()).x-.2)<1e-8 && std::abs(userCoordinateFrame(view.live).x-.2)<1e-8,"failed viewport apply rolls back document and live frame");
    if(argc>1)require(dialog.grab().save(QString::fromLocal8Bit(argv[1])),"dialog screenshot saved");
    control<QPushButton>(dialog,"placementSearchPreview")->click();dialog.reject();
    require(std::abs(userCoordinateFrame(view.live).x-.2)<1e-8,"close restores transient preview");
    dialog.show();control<QDoubleSpinBox>(dialog,"placementMinimum0")->setValue(40);
    require(results->rowCount()==0,"changing preferences clears stale recommendations");
    start->click();control<QPushButton>(dialog,"placementSearchCancel")->click();timer.restart();
    while(!start->isEnabled() && timer.elapsed()<30000){QApplication::processEvents();QThread::msleep(5);}
    require(results->rowCount()==0,"cancelled search cannot apply partial results");
    std::cout<<"Placement search UI lifecycle passed\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
