#include "TrajectoryOptimizationWorkbench.h"
#include "TrajectoryOptimizationService.h"
#include "ChaomaiPlaneOptimizer.h"
#include "JinhuaSpeedOptimizer.h"
#include "CoatingAnalysisWorkbenchLifecycle.h"
#include <QApplication>
#include <QOffscreenSurface>
#include <QOpenGLContext>
#include <GLRuntime/GLRuntime.h>
#include <SprayThicknessPredictionOpenGL/OpenGLThicknessPredictionBackend.h>
extern "C" void predict_row(const double*,int,const double*,const double*,int,const double*,int,const int*,int,const double*,double*,double*,float*,int);
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFile>
#include <QFont>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QJsonArray>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QProgressBar>
#include <QTemporaryDir>
#include <QThread>
#include <iostream>

using namespace robot_qt_viewer;
namespace {
    int failures = 0;
    void check(bool value, const char* text) {
        std::cout << (value ? "[OK] " : "[FAIL] ") << text << std::endl;
        if(!value) ++failures;
    }
    bool waitFor(TrajectoryOptimizationController& controller, int timeoutMs) {
        QElapsedTimer timer; timer.start();
        while(controller.busy() && timer.elapsed() < timeoutMs) {
            QApplication::processEvents(); QThread::msleep(20);
        }
        if(controller.busy()) controller.cancel();
        QApplication::processEvents();
        return !controller.busy();
    }
}
int main(int argc, char** argv)
{
    QApplication app(argc, argv);
    const auto commandLine = app.arguments();
    if(commandLine.contains(QStringLiteral("--jinhua-gpu-check"))) {try {
        QSurfaceFormat format;format.setVersion(4,3);format.setProfile(QSurfaceFormat::CoreProfile);
        QOffscreenSurface surface;surface.setFormat(format);surface.create();QOpenGLContext context;context.setFormat(format);
        check(context.create()&&context.makeCurrent(&surface)&&GLRuntime::instance().initialize(),"Actual OpenGL thickness context initializes");
        if(failures)return 1;
        spraythickness::ThicknessPredictionTask task;task.tool.sprayDirectionLocal=-Eigen::Vector3d::UnitZ();task.tool.powderFeedDirectionLocal=Eigen::Vector3d::UnitX();
        for(double x:{0.,.001,.003}) {sprayworkpiece::SurfaceSample point;point.position=Eigen::Vector3d(x,0,0);point.normal=Eigen::Vector3d::UnitZ();task.workpiece.samples.push_back(point);}
        task.workpiece.samples.back().position.y()=.001;task.workpiece.triangleIndices={0,1,2};
        spraytrajectory::SpraySegment segment;segment.sprayEnabled=true;
        const double times[]{0,.1,.3,.6};double packed[4*14]{};
        for(int i=0;i<4;++i){spraytrajectory::SprayPathPoint point;point.time=times[i];point.sprayEnabled=true;point.tcpPose.translation()=Eigen::Vector3d(i*.001,0,.12);segment.points.push_back(point);
            const double row[]{double(i),0,120,0,0,-1,1,0,0,0,-1,0,times[i],i<3?times[i+1]-times[i]:0};std::copy(row,row+14,packed+i*14);}
        task.trajectory.segments.push_back(segment);task.options.base.trajectorySamplingMode=spraythickness::TrajectorySamplingMode::OriginalPoints;task.options.spatialFiltering.enabled=true;
        task.options.spatialFiltering.contributionCutoffRatio=1e-10;
        const double positions[]{0,0,0,1,0,0,3,1,0},normals[]{0,0,1,0,0,1,0,0,1};
        auto cfg=jinhua_speed::defaultParameters();double maximumError=0,maximumRelativeError=0;
        for(bool history:{false,true})for(bool bvh:{false,true}) {
            task.options.enableHistoryCorrection=history;task.options.enableBvhOcclusion=bvh;cfg[17]=history;cfg[18]=bvh;
            spraythickness::opengl::OpenGLThicknessPredictionBackend backend;const auto gpu=backend.predict(task);
            double tau[3]{},last[3]{};float cpu[3]{};int checkpoint=3;
            predict_row(positions,1,positions,normals,3,packed,3,&checkpoint,1,cfg.data(),tau,last,cpu,1);
            check(gpu.field.results.size()==3,"GPU predictor returns complete fixture");
            for(int i=0;i<3;++i){const double error=std::abs(double(cpu[i])-1000*gpu.field.results[i].thickness);maximumError=std::max(maximumError,error);maximumRelativeError=std::max(maximumRelativeError,error/std::max(1e-6,std::abs(double(cpu[i]))));}
        }
        std::cout<<"Native/GPU maximum thickness error mm="<<maximumError<<std::endl;
        std::cout<<"Native/GPU maximum relative error="<<maximumRelativeError<<std::endl;
        // GPU geometry and calibration use float; native evaluation uses double.
        check(maximumError<1e-5&&maximumRelativeError<1e-4,"Native/GPU Gaussian/history/occlusion agree within 0.01 micrometer and 0.01 percent");
        return failures?1:0;
    } catch(const std::exception& error){std::cerr<<error.what()<<std::endl;return 1;}}

    if(commandLine.size() >= 3 && commandLine[1] == QStringLiteral("--run-request")) {
        try {
            QFile file(commandLine[2]); if(!file.open(QIODevice::ReadOnly)) return 2;
            const auto request = QJsonDocument::fromJson(file.readAll()).object();
            std::atomic_bool cancelled{false};
            const auto service=request.value(QStringLiteral("object_id")).toString()==QStringLiteral("jinhua.burner.variable_speed")?&runNativeJinhuaSpeedOptimization:&runNativePlaneOptimization;
            const auto result = service(request, request.value(QStringLiteral("output_dir")).toString(),
                commandLine.contains(QStringLiteral("--compare")), cancelled, [](double value, const QString& message) {
                    std::cout << value << " " << message.toStdString() << std::endl;
                });
            std::cout << QJsonDocument(result).toJson().constData() << std::endl;return 0;
        } catch(const std::exception& e) {std::cerr << e.what() << std::endl;return 1;}
    }
    check(jinhua_speed::numericalRegression(), "Jinhua CV/local/spread gradients, thin-stripe improvement below 5%, wall isolation and speed bounds");
    check(chaomai_plane::boundedSolverRegression(), "native bounded solver satisfies known KKT solution");
    std::atomic_bool stopped{true}; bool cancellationObserved = false;
    try {chaomai_plane::Context{stopped,{}}.check();} catch(const std::exception&) {cancellationObserved = true;}
    check(cancellationObserved, "domain cancellation is cooperative and independent of Qt");
    bool fractionalFlagsRejected = false;
    try {chaomai_plane::planFromJson({{"on",{0,.5,1}}});}
    catch(const std::exception& e) {fractionalFlagsRejected = std::string(e.what()).find("flags") != std::string::npos;}
    check(fractionalFlagsRejected, "JSON fractional spray flags cannot be truncated into valid intervals");
    bool backendObjectRejected = false;
    try {std::atomic_bool running{false};runNativePlaneOptimization({{QStringLiteral("object_id"),QStringLiteral("chaomai.pipe_plate.full")}}, QString{}, false, running, {});}
    catch(const std::exception& e) {backendObjectRejected = std::string(e.what()).find("registered only") != std::string::npos;}
    check(backendObjectRejected, "native service also refuses unrelated/full optimization objects");
    RobotQtViewerWorkbenchPackageRegistry registry;
    check(registerPaintingAnalysisWorkbenchContribution(registry), "register painting and optimization workbenches");
    const auto* descriptor = registry.registeredWorkbench(QStringLiteral("smrobot.mode.trajectory-optimization"));
    check(descriptor != nullptr && descriptor->descriptor.displayName == QStringLiteral("轨迹优化"), "optimization has a distinct catalog entry");
    QWidget root;
    auto* panel = new TrajectoryOptimizationPanel(&root);
    auto* controller = new TrajectoryOptimizationController(*panel, [] {
        QJsonObject options;
        options.insert(QStringLiteral("available"), false);
        return options;
    }, panel);
    check(panel->findChild<QLineEdit*>(QStringLiteral("optimizationPythonPath")) == nullptr, "native panel needs no interpreter");
    check(panel->object->count() == 3, "three explicit optimization objects");
    panel->object->setCurrentIndex(2);
    check(panel->object->currentText()==QStringLiteral("晋华燃烧器变速优化厚度法") && panel->optimize->isEnabled(),"Jinhua mode is registered with requested name");
    check(panel->minimumSpeed->value()==300 && panel->maximumSpeed->value()==700 && !panel->target->isEnabled(),"Burner speed range and automatic thickness reference are explicit");
    panel->object->setCurrentIndex(0);
    check(!panel->compare->isEnabled(), "comparison unavailable before optimization");
    panel->object->setCurrentIndex(1);
    check(!panel->optimize->isEnabled(), "full mode cannot invoke plane algorithm");
    controller->optimize();
    check(!controller->busy() && controller->session().result.isEmpty(), "controller also rejects full mode");
    panel->object->setCurrentIndex(0);
    check(panel->optimize->isEnabled(), "plane mode available");
    controller->optimize();
    check(!controller->busy() && controller->session().result.isEmpty(), "missing inputs cannot publish a result");

    check(panel->maximumCv->value()==5,"Burner acceptance requires coating-analysis CV strictly below 5 percent");
    check(panel->maximumSpread->value()==2&&panel->feedAxis->currentData().toInt()==0,"Burner exposes 2 micrometer peak-to-valley target and independent +X feed");
    {
        QTemporaryDir directory;QFile model(directory.filePath("fixture.stl")),trajectory(directory.filePath("fixture.txt"));
        model.open(QIODevice::WriteOnly);model.write("invalid mesh");model.close();trajectory.open(QIODevice::WriteOnly);trajectory.close();
        TrajectoryOptimizationPanel sharedPanel;
        TrajectoryOptimizationController sharedController(sharedPanel,[]{return QJsonObject{
            {"available",true},{"model","paper_gaussian"},{"spray_axis",QJsonArray{0,0,-1}},
            {"feed_axis",QJsonArray{0,1,0}},{"time_step_s",.005},{"history",true},{"bvh",true},{"auto_flip",true}};});
        sharedPanel.object->setCurrentIndex(2);sharedPanel.modelPath->setText(model.fileName());sharedPanel.trajectoryPath->setText(trajectory.fileName());sharedPanel.outputPath->setText(directory.path());
        sharedController.optimize();check(waitFor(sharedController,10000),"Invalid shared fixture fails safely");
        const auto request=sharedController.session().request,prediction=request.value("prediction").toObject();
        check(prediction.value("feed_axis").toArray()==QJsonArray{0,1,0}&&prediction.value("spray_axis").toArray()==QJsonArray{0,0,-1}&&prediction.value("time_step_s").toDouble()==.005,"Shared coating-analysis axes and time step are never overridden");
        check(request.value("maximum_cv_percent").toDouble()==5&&request.value("negative_z").toBool(),"CV gate and spray direction use frozen request settings");
        check(sharedController.session().result.isEmpty(),"Invalid GPU input cannot publish an accepted optimization");
        sharedPanel.shareCoating->setChecked(false);sharedPanel.feedAxis->setCurrentIndex(0);sharedPanel.maximumSpread->setValue(2);
        sharedController.optimize();check(waitFor(sharedController,10000),"Independent range request fails invalid fixture safely");
        const auto independent=sharedController.session().request;
        check(independent.value("prediction").toObject().value("feed_axis").toArray()==QJsonArray{1,0,0}&&independent.value("maximum_thickness_spread_um").toDouble()==2&&independent.value("refinement_rounds").toInt()==5,"UI forwards independent +X feed, 2um spread and full-GPU refinement");
    }

    const auto args = app.arguments();
    if(args.size() >= 3 && (args[1] == QStringLiteral("--capture") || args[1] == QStringLiteral("--capture-burner"))) {
        if(args[1] == QStringLiteral("--capture-burner"))panel->object->setCurrentIndex(2);
        // The Windows platform font engine renders the production UI. Keep
        // this test window off the user's screen while capturing its layout.
        app.setFont(QFont(QStringLiteral("Microsoft YaHei"), 9));
        root.setAttribute(Qt::WA_DontShowOnScreen);
        auto* layout = new QHBoxLayout(&root);
        layout->addWidget(panel->inputs, 1); layout->addWidget(panel, 1);
        root.resize(1180, 1050); root.show(); QApplication::processEvents();
        check(root.grab().save(args[2]+QStringLiteral("/optimization_ui.png")), "capture production UI layout with Windows fonts");
    }
    if(args.size() >= 5 && args[1] == QStringLiteral("--jinhua-cancel")) {
        panel->object->setCurrentIndex(2);panel->shareCoating->setChecked(false);panel->modelPath->setText(args[2]);panel->trajectoryPath->setText(args[3]);panel->outputPath->setText(args[4]);
        controller->optimize();QElapsedTimer timer;timer.start();
        while(controller->busy()&&panel->progress->value()<25&&timer.elapsed()<30000){QApplication::processEvents();QThread::msleep(10);}
        check(controller->busy(),"Cancellation reaches a running Jinhua influence computation");controller->cancel();
        check(waitFor(*controller,20000),"Jinhua cooperative cancellation joins worker safely");
        check(controller->session().result.isEmpty(),"Cancelled Jinhua computation has no accepted session result");
    }
    if(args.size() >= 5 && args[1] == QStringLiteral("--jinhua-real")) {
        panel->object->setCurrentIndex(2);panel->shareCoating->setChecked(false);panel->timeStep->setValue(.005);
        panel->modelPath->setText(args[2]);panel->trajectoryPath->setText(args[3]);panel->outputPath->setText(args[4]);
        controller->optimize();check(controller->busy(),"Jinhua real UI request is asynchronous");
        check(waitFor(*controller,1200000),"Jinhua actual model run completes");
        const auto result=controller->session().result;std::cout<<QJsonDocument(result).toJson().constData()<<std::endl;
        if(args.contains(QStringLiteral("--expect-unmet-cv")))check(!result.value(QStringLiteral("accepted")).toBool()&&!result.value(QStringLiteral("meets_requested_cv")).toBool(),"Unmet full coating-analysis CV gate cannot publish success");
        else check(result.value(QStringLiteral("accepted")).toBool(),"Full coating-analysis GPU CV meets requested threshold");
        check(result.value(QStringLiteral("max_pose_matrix_error")).toDouble(1.)==0.,"All source poses stay exactly fixed");
        check(result.value(QStringLiteral("minimum_speed_mm_s")).toDouble()>=300-1e-6 && result.value(QStringLiteral("maximum_speed_mm_s")).toDouble(1e9)<=700+1e-6,"Every optimized speed respects 300-700mm/s");
        const auto before=result.value(QStringLiteral("before")).toObject(),after=result.value(QStringLiteral("after")).toObject();
        check(after.value(QStringLiteral("cv_percent")).toDouble(1e9)<before.value(QStringLiteral("cv_percent")).toDouble(),"Same full-area sample set has lower CV");
        std::cout<<"JINHUA_RUN_DIRECTORY "<<controller->session().runDirectory.toStdString()<<std::endl;
        if(args.contains(QStringLiteral("--compare"))) {
            controller->compare();check(waitFor(*controller,1200000),"Jinhua comparison fully recomputes");
            check(controller->session().result.value(QStringLiteral("comparison_recomputed")).toBool(),"Jinhua comparison uses actual predictor");
        }
        panel->minimumSpeed->setValue(301);check(controller->session().result.isEmpty(),"Speed-bound edits invalidate Jinhua result");
    }
    if(args.size() >= 5 && args[1] == QStringLiteral("--real")) {
        panel->shareCoating->setChecked(false); panel->timeStep->setValue(.02);
        panel->modelPath->setText(args[2]); panel->trajectoryPath->setText(args[3]);
        panel->outputPath->setText(args[4]);
        controller->optimize();
        check(controller->busy(), "real request starts asynchronously");
        check(!panel->object->isEnabled() && panel->cancel->isEnabled(), "inputs locked and cancellation enabled while running");
        check(waitFor(*controller, 900000), "real optimization completes within budget");
        std::cout << controller->session().status.toStdString() << std::endl;
        const auto result = controller->session().result;
        std::cout << QJsonDocument(result).toJson().constData() << std::endl;
        check(result.value(QStringLiteral("accepted")).toBool(), "real trajectory accepted after dense verification");
        check(result.value(QStringLiteral("dense_validation")).toObject().value(QStringLiteral("max_relative_error_percent")).toDouble(1e9) <= 10., "dense thickness meets requested +/-10 percent");
        check(panel->compare->isEnabled(), "comparison enabled for actual result");
        const auto duration = result.value(QStringLiteral("optimized_duration_s")).toDouble();
        check(duration > 0, "result contains actual optimized timing");
        controller->compare();
        check(waitFor(*controller, 600000), "comparison recomputation completes");
        check(controller->session().result.value(QStringLiteral("comparison_recomputed")).toBool(), "button recalculates both thickness fields");
        check(panel->findChild<QDialog*>(QStringLiteral("optimizationThicknessComparisonDialog")) != nullptr, "comparison opens real plot dialog");
        panel->resize(440, 1000); panel->show(); QApplication::processEvents();
        panel->grab().save(args[4]+QStringLiteral("/right_panel.png"));
        panel->inputs->resize(520, 1000); panel->inputs->show(); QApplication::processEvents();
        panel->inputs->grab().save(args[4]+QStringLiteral("/left_panel.png"));
        panel->tolerance->setValue(9.);
        check(controller->session().result.isEmpty() && !panel->compare->isEnabled(), "changed target invalidates previous result");
        qputenv("RS2026_OPTIMIZATION_NO_CACHE", "1");
        controller->optimize();
        check(controller->busy(), "second request can start");
        // Cooperatively cancel inside the actual native predictor, not just
        // before startup. The request bypasses fields cached by the first run.
        QElapsedTimer cancelTimer; cancelTimer.start();
        while(controller->busy() && panel->progress->value() < 20 && cancelTimer.elapsed() < 30000) {
            QApplication::processEvents(); QThread::msleep(20);
        }
        check(controller->busy(), "cancellation reaches a running native calculation");
        controller->cancel();
        check(waitFor(*controller, 10000), "cancel terminates computation");
        check(controller->session().result.isEmpty(), "cancelled request cannot become an accepted trajectory");
        controller->optimize(); controller->clear(); QApplication::processEvents();
        check(!controller->busy() && controller->session().result.isEmpty(), "release joins native worker and ignores stale queued callbacks");
        qunsetenv("RS2026_OPTIMIZATION_NO_CACHE");
    }
    controller->clear();
    check(controller->session().result.isEmpty() && panel->modelPath->text().isEmpty(), "project release clears transient session");
    std::cout << "Failures: " << failures << std::endl;
    return failures ? 1 : 0;
}
