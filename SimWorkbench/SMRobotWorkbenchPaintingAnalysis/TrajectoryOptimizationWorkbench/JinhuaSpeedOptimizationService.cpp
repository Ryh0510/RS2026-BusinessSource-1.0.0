#include "TrajectoryOptimizationService.h"
#include "JinhuaSpeedOptimizer.h"
#include "PaintingAnalysisMeshAdapter.h"
#include "ThicknessUniformityAnalysis.h"
#include <AssetCore/AssimpMeshLoader.h>
#include <SprayThicknessPredictionOpenGL/OpenGLThicknessPredictionBackend.h>
#include <GLRuntime/GLRuntime.h>
#include <QCoreApplication>
#include <QMetaObject>
#include <QThread>
#include <QOffscreenSurface>
#include <QOpenGLContext>
#include <limits>
#include <future>
#include <numeric>
#include <QCryptographicHash>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QImage>
#include <QJsonDocument>
#include <QPainter>
#include <QSaveFile>
#include <QTextStream>
#include <QLocale>
#include <QtEndian>
#include <QRegularExpression>
#include <algorithm>
#include <chrono>
#include <cstring>
#include <stdexcept>
namespace robot_qt_viewer {namespace {
using namespace jinhua_speed;
const char* burnerId="jinhua.burner.variable_speed";
QByteArray bytes(const QString& path){QFile file(path);if(!file.open(QIODevice::ReadOnly))throw std::runtime_error(("Cannot read "+path).toStdString());return file.readAll();}
QString hash(const QByteArray& data){return QString::fromLatin1(QCryptographicHash::hash(data,QCryptographicHash::Sha256).toHex());}
void save(const QString& path,const QByteArray& data){QSaveFile file(path);if(!file.open(QIODevice::WriteOnly)||file.write(data)!=data.size()||!file.commit())throw std::runtime_error(("Cannot save "+path).toStdString());}
Json fromQt(const QJsonObject& j){const auto b=QJsonDocument(j).toJson(QJsonDocument::Compact);return Json::parse(b.constData(),b.constData()+b.size());}
QJsonObject toQt(const Json& j){return QJsonDocument::fromJson(QByteArray::fromStdString(j.dump())).object();}
struct Input {Plan plan;Json metadata;std::vector<std::string> comments;};
Input readPlan(const QByteArray& data) {
    Input input;std::vector<double> values;
    for(const auto& line:QString::fromUtf8(data).remove(QChar(0xfeff)).split('\n')) {
        const auto text=line.trimmed();if(text.isEmpty())continue;
        if(text.startsWith('#')) {
            if(text.startsWith(QStringLiteral("# RWS_JOINT_SEEDS_V1 ")))input.metadata=Json::parse(text.mid(QStringLiteral("# RWS_JOINT_SEEDS_V1 ").size()).toStdString());
            else input.comments.push_back(line.toStdString());continue;
        }
        for(const auto& word:text.split(QRegularExpression(QStringLiteral("[\\s,]+")),Qt::SkipEmptyParts)) {
            bool ok=false;double value=word.toDouble(&ok);if(!ok||!std::isfinite(value))throw std::runtime_error("Invalid numeric TCP input.");values.push_back(value);
        }
    }
    if(values.size()%17 || values.size()<34)throw std::runtime_error("Trajectory needs row-major TCP 4x4 matrices and time (17 numbers/point).");
    for(size_t i=0;i<values.size();i+=17) {
        Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();for(int r=0;r<4;++r)for(int c=0;c<4;++c)pose.matrix()(r,c)=values[i+4*r+c];
        if((pose.matrix().row(3)-Eigen::RowVector4d(0,0,0,1)).norm()>1e-10)throw std::runtime_error("Invalid homogeneous TCP matrix.");
        input.plan.poses.push_back(pose);input.plan.times.push_back(values[i+16]);input.plan.spray.push_back(true);
    }
    if(input.metadata.is_object()&&input.metadata.contains("spray_execution")) {
        const auto& execution=input.metadata.at("spray_execution");if(execution.contains("spray_enabled")) {
            const auto& flags=execution.at("spray_enabled");if(!flags.is_array()||flags.size()!=input.plan.poses.size())throw std::runtime_error("Invalid spray flag count.");
            for(size_t i=0;i<flags.size();++i){if(!flags[i].is_boolean())throw std::runtime_error("Invalid spray flag type.");input.plan.spray[i]=flags[i].get<bool>();}
        }
    }
    return input;
}
// Keep the original analysis topology and normals, including repeated corners.
sprayworkpiece::WorkpieceModel analysisWorkpiece(const QString& path) {
    // Independent importer instance: same Assimp topology as AssetManager,
    // without racing its GUI-owned weak-model cache from the worker thread.
    assetcore::AssimpMeshLoader loader;const auto model=loader.load(path.toUtf8().constData(),.001f);
    if(!model)throw std::runtime_error("Cannot load coating-analysis mesh: "+loader.lastError());
    return PaintingAnalysisMeshAdapter::build(*model,"Jinhua",path.toUtf8().constData()).workpiece;
}
Surface optimizerSurface(const sprayworkpiece::WorkpieceModel& workpiece) {
    Surface mesh;
    for(const auto& sample:workpiece.samples) {
        if(!sample.valid||!sample.position.allFinite()||!sample.normal.allFinite())throw std::runtime_error("Invalid analysis vertex.");
        const auto p=(1000*sample.position).eval();const auto n=sample.normal.normalized().eval();
        mesh.positions.push_back({p.x(),p.y(),p.z()});mesh.normals.push_back({n.x(),n.y(),n.z()});
    }
    for(size_t i=0;i+2<workpiece.triangleIndices.size();i+=3) {
        Triangle t;for(int k=0;k<3;++k)t[k]=mesh.positions.at(workpiece.triangleIndices[i+k]);
        const Eigen::Vector3d a(t[0].data()),b(t[1].data()),c(t[2].data());
        if((b-a).cross(c-a).squaredNorm()>1e-20)mesh.triangles.push_back(t);
    }
    if(mesh.triangles.empty()||mesh.positions.empty())throw std::runtime_error("Empty coating-analysis mesh.");
    return mesh;
}
spraytrajectory::SprayTrajectory gpuTrajectory(const Plan& plan) {
    spraytrajectory::SpraySegment segment;segment.sprayEnabled=true;segment.processId="paper_gaussian";
    for(size_t k=0;k<plan.poses.size();++k) {
        spraytrajectory::SprayPathPoint p;p.tcpPose=plan.poses[k];p.tcpPose.translation()*=.001;
        p.time=plan.times[k];p.sprayEnabled=plan.spray[k];p.processId=segment.processId;segment.points.push_back(p);
    }
    spraytrajectory::SprayTrajectory result;result.segments.push_back(std::move(segment));return result;
}
Json coatingMetrics(const spraythickness::ThicknessField& field,double reference) {
    const auto stats=calculateThicknessUniformityStatistics(field,-std::numeric_limits<double>::max(),std::numeric_limits<double>::max());
    if(!stats.valid||!stats.coefficientOfVariationValid||stats.includedVertexCount!=stats.totalVertexCount)throw std::runtime_error("Incomplete coating-analysis statistics.");
    const double mean=stats.meanThicknessMeters*1e6;double mse=0,maxError=0,within=0,covered=0;
    std::vector<double> values;values.reserve(field.results.size());
    for(const auto& point:field.results){const double h=point.thickness*1e6,e=h/reference-1;values.push_back(h);mse+=e*e;maxError=std::max(maxError,std::abs(e));within+=std::abs(e)<=.1;covered+=h>.01*reference;}
    std::sort(values.begin(),values.end());
    return {{"spread_um",(stats.maximumThicknessMeters-stats.minimumThicknessMeters)*1e6},{"min_um",stats.minimumThicknessMeters*1e6},{"max_um",stats.maximumThicknessMeters*1e6},{"mean_um",mean},
        {"cv_percent",100*stats.coefficientOfVariation},{"variance_um2",stats.varianceSquareMeters*1e12},{"standard_deviation_um",stats.standardDeviationMeters*1e6},
        {"rms_relative_error_percent",100*std::sqrt(mse/values.size())},{"max_relative_error_percent",100*maxError},
        {"vertex_fraction_within_baseline_mean_10percent",within/values.size()},{"covered_vertex_fraction",covered/values.size()},
        {"p05_um",values[size_t(.05*(values.size()-1))]},{"p95_um",values[size_t(.95*(values.size()-1))]},
        {"sample_count",stats.totalVertexCount},{"included_vertex_count",stats.includedVertexCount},{"included_ratio",stats.includedRatio}};
}
void validateCoatingAnalysis(Result& result,const sprayworkpiece::WorkpieceModel& workpiece,const Plan& original,
    const Parameters& cfg,const Options& o,double maximumCv,const Context& ctx,const std::vector<double>* originalThicknessUm=nullptr) {
    // QOffscreenSurface owns a platform surface and must be created on the GUI thread.
    QSurfaceFormat format;format.setVersion(4,3);format.setProfile(QSurfaceFormat::CoreProfile);
    const auto create=[format] {
        auto* raw=new QOffscreenSurface;raw->setFormat(format);raw->create();
        return std::shared_ptr<QOffscreenSurface>(raw,[](QOffscreenSurface* surface){
            if(QThread::currentThread()==surface->thread())delete surface;else surface->deleteLater();});
    };
    std::shared_ptr<QOffscreenSurface> surface;auto* app=QCoreApplication::instance();
    if(app&&QThread::currentThread()!=app->thread()) {
        auto promise=std::make_shared<std::promise<std::shared_ptr<QOffscreenSurface>>>();auto ready=promise->get_future();
        if(!QMetaObject::invokeMethod(app,[promise,create]{try{promise->set_value(create());}catch(...){promise->set_exception(std::current_exception());}},Qt::QueuedConnection))throw std::runtime_error("Cannot schedule GPU validation surface.");
        // Never block GUI shutdown in the controller's worker join. The queued
        // callback owns its promise and surface even if cancellation wins.
        while(ready.wait_for(std::chrono::milliseconds(20))!=std::future_status::ready)ctx.check();
        surface=ready.get();
    } else surface=create();
    ctx.check();
    QOpenGLContext context;context.setFormat(format);
    if(!surface->isValid()||!context.create()||!context.makeCurrent(surface.get())||!GLRuntime::instance().initialize())throw std::runtime_error("Coating-analysis GPU validation is unavailable; no result accepted.");
    spraythickness::ThicknessPredictionTask task;task.workpiece=workpiece;
    task.tool.sprayDirectionLocal=Eigen::Vector3d(0,0,o.negativeZ?-1.:1.);task.tool.powderFeedDirectionLocal=o.feedAxis;
    task.process.id="paper_gaussian";task.options.base.trajectorySamplingMode=spraythickness::TrajectorySamplingMode::ResampleByTimeStep;
    task.options.base.timeStep=o.maximumTimeStep;task.options.spatialFiltering.enabled=true;task.options.spatialFiltering.contributionCutoffRatio=cfg[15];
    task.options.base.autoFlipBackFacingNormals=cfg[19]!=0;task.options.enableBvhOcclusion=cfg[18]!=0;task.options.enableHistoryCorrection=cfg[17]!=0;
    task.options.shadowBiasMeters=cfg[16]*.001;
    auto& d=task.options.deposition;d.amplitudeMillimeters=cfg[0];d.rotationRadians=cfg[1];d.phiOffsetRadians=cfg[2];d.psiOffsetRadians=cfg[3];
    d.sigmaPhiRadians=cfg[4];d.sigmaPsiRadians=cfg[5];d.referenceDistanceMeters=cfg[6]*.001;d.referenceAngleDegrees=cfg[7];d.referenceExposureSeconds=cfg[8];
    auto& h=task.options.history;h.correctionAmplitude=cfg[10];h.historyScaleSeconds=cfg[11];h.referenceHistorySeconds=cfg[12];h.coolingTimeSeconds=cfg[13];h.activityThresholdRatio=cfg[14];
    if(cfg[9]!=1)throw std::runtime_error("Coating-analysis validation requires process_scale=1.");
    spraythickness::ThicknessPredictionExecution execution;execution.cancelRequested=&ctx.cancelled;
    spraythickness::opengl::OpenGLThicknessPredictionBackend backend;
    spraythickness::ThicknessPredictionResult before;
    if(originalThicknessUm) {
        if(originalThicknessUm->size()!=workpiece.samples.size())throw std::runtime_error("Baseline GPU cache size mismatch.");
        before.field.results.resize(originalThicknessUm->size());for(size_t k=0;k<originalThicknessUm->size();++k)before.field.results[k].thickness=(*originalThicknessUm)[k]*1e-6;
    } else {ctx.report(.92,"Full coating-analysis GPU prediction: original trajectory");task.trajectory=gpuTrajectory(original);before=backend.predict(task,execution);}
    ctx.report(.95,"Full coating-analysis GPU prediction: optimized trajectory");task.trajectory=gpuTrajectory(result.plan);const auto after=backend.predict(task,execution);
    if(before.field.results.size()!=workpiece.samples.size()||after.field.results.size()!=workpiece.samples.size())throw std::runtime_error("Incomplete full-model GPU prediction.");
    const auto initial=calculateThicknessUniformityStatistics(before.field,-std::numeric_limits<double>::max(),std::numeric_limits<double>::max());
    const double target=initial.meanThicknessMeters*1e6;if(!(target>0))throw std::runtime_error("No positive full-model baseline.");
    const auto b=coatingMetrics(before.field,target),a=coatingMetrics(after.field,target);
    auto& r=result.report;r["native_sample_before"]=r["before"];r["native_sample_after"]=r["after"];
    auto enrichedBefore=b,enrichedAfter=a;
    const auto optimizerMesh=optimizerSurface(workpiece);
    std::vector<double> oldValues,newValues;oldValues.reserve(workpiece.samples.size());newValues.reserve(workpiece.samples.size());
    for(size_t k=0;k<workpiece.samples.size();++k){oldValues.push_back(before.field.results[k].thickness*1e6);newValues.push_back(after.field.results[k].thickness*1e6);}
    const auto beforeSpatial=localUniformityMetrics(optimizerMesh,oldValues,o,ctx),afterSpatial=localUniformityMetrics(optimizerMesh,newValues,o,ctx);
    for(auto it=beforeSpatial.begin();it!=beforeSpatial.end();++it)enrichedBefore[it.key()]=it.value();
    for(auto it=afterSpatial.begin();it!=afterSpatial.end();++it)enrichedAfter[it.key()]=it.value();
    r["before"]=enrichedBefore;r["after"]=enrichedAfter;r["dense_validation"]=enrichedAfter;r["maximum_cv_percent_exclusive"]=maximumCv;
    r["meets_requested_cv"]=a["cv_percent"].get<double>()<maximumCv;
    r["maximum_thickness_spread_um"]=o.maximumThicknessSpread;
    r["meets_requested_thickness_spread"]=o.maximumThicknessSpread<=0||a["spread_um"].get<double>()<=o.maximumThicknessSpread;
    r["accepted"]=r["meets_requested_cv"].get<bool>()&&r["meets_requested_thickness_spread"].get<bool>()&&(o.maximumThicknessSpread>0||a["cv_percent"].get<double>()<b["cv_percent"].get<double>());
    r["acceptance_metric"]=o.maximumThicknessSpread>0?"full_model_peak_to_valley_um_and_CV":"full_model_CV";
    r["baseline_gpu_field_reused"]=originalThicknessUm!=nullptr;
    r["statistics_method"]="calculateThicknessUniformityStatistics; equal weight per original analysis vertex; automatic full range; includes zeros";
    r["validation_backend"]="OpenGLThicknessPredictionBackend; same as coating-analysis Full model spatial filtering";
    r["validation_time_step_s"]=o.maximumTimeStep;r["validation_surface_samples"]=workpiece.samples.size();
    r["target_um"]=target;r["target_rule"]="Original full coating-analysis vertex mean; no user target thickness";
    r["scope"]="Complete original coating-analysis mesh vertices, equal weight, no ROI or range exclusion";
    result.validationField={};auto& f=result.validationField;
    for(size_t k=0;k<workpiece.samples.size();++k) {
        const auto p=(1000*workpiece.samples[k].position).eval();f.positions.push_back({p.x(),p.y(),p.z()});
        f.weights.push_back(1./workpiece.samples.size());f.before.push_back(before.field.results[k].thickness*1e6);f.after.push_back(after.field.results[k].thickness*1e6);
    }
    ctx.report(.98,"Coating-analysis complete vertices CV: "+std::to_string(b["cv_percent"].get<double>())+"% -> "+std::to_string(a["cv_percent"].get<double>())+"%, peak-to-valley "+std::to_string(a["spread_um"].get<double>())+" um");
}
QByteArray exportTrajectory(const Input& input,const Plan& plan) {
    QByteArray result;QTextStream stream(&result,QIODevice::WriteOnly);stream.setLocale(QLocale::c());stream.setRealNumberPrecision(17);
    if(input.metadata.is_object()) {
        auto meta=input.metadata;
        if(meta.contains("points")) {
            if(meta["points"].size()!=plan.poses.size())throw std::runtime_error("Invalid exact seed count.");
            for(size_t i=0;i<plan.times.size();++i){meta["points"][i]["time"]=plan.times[i];meta["points"][i].erase("qd");meta["points"][i].erase("qdd");}
        }
        // Pose seeds/flags/source stations survive, timing certificates do not.
        meta.erase("spray_axis_continuity");meta["motion"]="cartesian_linear";stream<<"# RWS_JOINT_SEEDS_V1 "<<QString::fromStdString(meta.dump())<<'\n';
    }
    for(const auto& comment:input.comments)stream<<QString::fromStdString(comment)<<'\n';
    for(size_t i=0;i<plan.poses.size();++i){for(int r=0;r<4;++r){for(int c=0;c<4;++c){if(c)stream<<' ';stream<<plan.poses[i].matrix()(r,c);}stream<<'\n';}stream<<plan.times[i]<<"\n\n";}
    stream.flush();return result;
}
QColor color(double value,double maximum) {
    const double t=std::clamp(value/maximum,0.,1.);return QColor::fromHsvF((1-t)*.68,.85,.92);
}
void graph(const QString& path,const Result& result,const Plan& original) {
    QImage image(1700,1180,QImage::Format_RGB32);image.fill(Qt::white);QPainter p(&image);p.setRenderHint(QPainter::Antialiasing);p.setFont(QFont(QStringLiteral("Microsoft YaHei"),11));p.setPen(QColor("#243a4a"));
    p.drawText(QRectF(30,15,1640,45),Qt::AlignCenter,QStringLiteral("晋华燃烧器：仅变速优化厚度（相同采样、相同色标）"));
    const auto& r=result.report;const auto& f=result.validationField;double zlo=1e100,zhi=-1e100,max=0;
    for(size_t k=0;k<f.positions.size();++k){zlo=std::min(zlo,f.positions[k][2]);zhi=std::max(zhi,f.positions[k][2]);max=std::max({max,f.before[k],f.after[k]});}
    for(int which=0;which<2;++which) {
        const QRectF area(75+which*825,130,720,570);p.setPen(QColor("#777777"));p.setBrush(Qt::NoBrush);p.drawRect(area);
        for(size_t k=0;k<f.positions.size();++k){const auto& point=f.positions[k];const double theta=std::atan2(point[1],point[0]);const double x=area.left()+(point[2]-zlo)/std::max(1e-12,zhi-zlo)*area.width(),y=area.bottom()-(theta+3.141592653589793)/6.283185307179586*area.height();p.setPen(Qt::NoPen);p.setBrush(color(which?f.after[k]:f.before[k],max));p.drawEllipse(QPointF(x,y),1.7,1.7);}
        const auto m=r[which?"after":"before"];p.setPen(QColor("#243a4a"));
        p.drawText(QRectF(area.left(),70,area.width(),55),Qt::AlignCenter,QStringLiteral("%1  均值 %2 μm；涂层分析 CV %3%")
            .arg(which?QStringLiteral("优化后"):QStringLiteral("优化前")).arg(m["mean_um"].get<double>(),0,'f',3).arg(m["cv_percent"].get<double>(),0,'f',3));
        p.drawText(QRectF(area.left(),710,area.width(),30),Qt::AlignCenter,QStringLiteral("模型 Z / mm，纵向为绕Z轴方位角（−π～π）"));
    }
    for(int k=0;k<680;++k){p.setPen(color(max*k/679,max));p.drawLine(505+k,775,505+k,797);}p.setPen(QColor("#243a4a"));p.drawText(435,793,QStringLiteral("0 μm"));p.drawText(1200,793,QString::number(max,'f',3)+QStringLiteral(" μm"));
    const QRectF plot(90,880,1510,190);p.setPen(QColor("#777777"));p.setBrush(Qt::NoBrush);p.drawRect(plot);
    const int count=int(original.poses.size())-1;double vmax=700;
    for(int i=0;i<count;++i)vmax=std::max(vmax,(original.poses[i+1].translation()-original.poses[i].translation()).norm()/(original.times[i+1]-original.times[i]));
    for(int which=0;which<2;++which){const auto& plan=which?result.plan:original;p.setPen(QPen(which?QColor("#008c95"):QColor("#df8a24"),1));QPointF prev;
        for(int i=0;i<count;++i){const double v=(plan.poses[i+1].translation()-plan.poses[i].translation()).norm()/(plan.times[i+1]-plan.times[i]);QPointF point(plot.left()+i*plot.width()/count,plot.bottom()-v/vmax*plot.height());if(i)p.drawLine(prev,point);prev=point;}}
    p.setPen(QColor("#243a4a"));p.drawText(QRectF(90,835,1510,30),Qt::AlignCenter,QStringLiteral("逐段TCP速度：橙色=原始，青色=优化；横轴=段序号，纵轴=0～%1 mm/s").arg(vmax,0,'f',1));
    p.drawText(QRectF(80,1090,1540,55),Qt::AlignCenter,QStringLiteral("位置、姿态、点数、喷涂开关保持；预测含高斯喷幅、热历史和STL遮挡。原始分析网格全部顶点等权统计，包含零厚度点。"));p.end();if(!image.save(path))throw std::runtime_error("Cannot save comparison image.");
}
}
QJsonObject runNativeJinhuaSpeedOptimization(const QJsonObject& qt,const QString& directory,bool compareOnly,
    const std::atomic_bool& cancelled,const std::function<void(double,const QString&)>& progress) {
    const auto began=std::chrono::steady_clock::now();const auto request=fromQt(qt);
    if(request.value("object_id",std::string())!=burnerId)throw std::runtime_error("Jinhua speed mode object mismatch.");
    const QString model=QString::fromStdString(request.at("model_path")),trajectory=QString::fromStdString(request.at("trajectory_path"));
    const auto modelBytes=bytes(model),trajectoryBytes=bytes(trajectory);const auto workpiece=analysisWorkpiece(model);const auto mesh=optimizerSurface(workpiece);const auto input=readPlan(trajectoryBytes);
    Options options;options.minimumSpeed=request.value("minimum_speed_mm_s",300.);options.maximumSpeed=request.value("maximum_speed_mm_s",700.);options.maximumNeighborRatio=request.value("maximum_neighbor_speed_ratio",1.5);
    options.trainingSamples=request.value("training_samples",12000);options.validationSamples=request.value("validation_samples",36000);options.iterations=request.value("iterations",220);options.spatialStep=request.value("spatial_step_mm",2.);
    auto cfg=defaultParameters();const auto pred=request.value("prediction",Json::object());options.maximumTimeStep=pred.value("time_step_s",.02);options.negativeZ=request.value("negative_z",true);
    const auto feed=pred.value("feed_axis",Json::array({0,1,0}));if(feed.size()!=3)throw std::runtime_error("Invalid feed axis.");options.feedAxis=Eigen::Vector3d(feed[0].get<double>(),feed[1].get<double>(),feed[2].get<double>());
    cfg[17]=pred.value("history",true);cfg[18]=pred.value("bvh",true);cfg[19]=pred.value("auto_flip",true);
    const char* names[]={"amplitudeMillimeters","rotationRadians","phiOffsetRadians","psiOffsetRadians","sigmaPhiRadians","sigmaPsiRadians","referenceDistanceMeters","referenceAngleDegrees","referenceExposureSeconds","process_scale","correctionAmplitude","historyScaleSeconds","referenceHistorySeconds","coolingTimeSeconds","activityThresholdRatio","contributionCutoffRatio","shadow_bias_mm"};
    for(int k=0;k<17;++k)if(pred.contains(names[k]))cfg[k]=pred[names[k]].get<double>()*(k==6?1000:1);
    for(double x:cfg)if(!std::isfinite(x))throw std::runtime_error("Nonfinite prediction parameter.");
    for(int k:{0,4,5,6,8,11,12,13})if(cfg[k]<=0)throw std::runtime_error("Prediction scale parameters must be positive.");
    if(cfg[15]<=0||cfg[15]>=1||cfg[16]<0)throw std::runtime_error("Invalid prediction cutoff/bias.");
    Context ctx{cancelled,[&](double x,const std::string& message){if(progress)progress(x,QString::fromStdString(message));}};
    if(!QDir().mkpath(directory))throw std::runtime_error("Cannot create output folder.");
    const double maximumCv=request.value("maximum_cv_percent",5.);
    if(!std::isfinite(maximumCv)||maximumCv<=0)throw std::runtime_error("Invalid coating-analysis CV threshold.");
    const auto spray=pred.value("spray_axis",options.negativeZ?Json::array({0,0,-1}):Json::array({0,0,1}));
    if(spray!=(options.negativeZ?Json::array({0,0,-1}):Json::array({0,0,1})))throw std::runtime_error("Spray-axis settings disagree with negative_z.");
    options.maximumCvPercent=maximumCv;options.maximumThicknessSpread=request.value("maximum_thickness_spread_um",0.);
    options.spreadSmoothing=request.value("spread_smoothing_um",.025);
    options.localUniformityWeight=request.value("local_uniformity_weight",1.);
    options.spreadPenalty=request.value("spread_penalty",.1);
    if(request.contains("critical_vertex_indices"))options.criticalVertices=request.at("critical_vertex_indices").get<std::vector<size_t>>();
    if(request.contains("initial_trajectory_path")) {
        const auto seed=readPlan(bytes(QString::fromStdString(request.at("initial_trajectory_path")))).plan;
        if(seed.poses.size()!=input.plan.poses.size()||seed.spray!=input.plan.spray)throw std::runtime_error("Warm start changed trajectory identity.");
        for(size_t k=0;k<seed.poses.size();++k)if((seed.poses[k].matrix()-input.plan.poses[k].matrix()).norm()>1e-12)throw std::runtime_error("Warm start changed a TCP pose.");
        options.initialTimes=seed.times;
    }
    Result result;
    if(compareOnly) {
        const auto saved=bytes(directory+"/result.json");const auto report=Json::parse(saved.constData(),saved.constData()+saved.size());
        if(report["model_sha256"]!=hash(modelBytes).toStdString()||report["trajectory_sha256"]!=hash(trajectoryBytes).toStdString())throw std::runtime_error("Inputs changed since optimization.");
        const QString path=directory+"/"+QString::fromStdString(report["trajectory_file"]);const auto data=bytes(path);
        if(report["optimized_trajectory_sha256"]!=hash(data).toStdString())throw std::runtime_error("Optimized trajectory changed since verification.");
        result=compare(mesh,input.plan,readPlan(data).plan,cfg,options,ctx);
        const auto recomputed=result.report;result.report=report;
        for(auto it=recomputed.begin();it!=recomputed.end();++it)result.report[it.key()]=it.value();
    } else result=optimize(mesh,input.plan,cfg,options,ctx);
    validateCoatingAnalysis(result,workpiece,input.plan,cfg,options,maximumCv,ctx);
    if(!compareOnly) {
        const int rounds=request.value("refinement_rounds",5);if(rounds<1||rounds>8)throw std::runtime_error("Invalid refinement budget.");
        const auto violation=[&](const Result& r){return std::max(options.maximumThicknessSpread>0?r.report["after"]["spread_um"].get<double>()/options.maximumThicknessSpread:0.,r.report["after"]["cv_percent"].get<double>()/maximumCv);};
        const auto uniformity=[&](const Result& r){const auto& a=r.report["after"];return std::pow(a["cv_percent"].get<double>()/100,2)+options.localUniformityWeight*std::pow(a["local_neighbor_rms_percent"].get<double>()/100,2);};
        const auto better=[&](const Result& a,const Result& b){
            const bool af=a.report["accepted"].get<bool>(),bf=b.report["accepted"].get<bool>();
            if(af!=bf)return af;return af?uniformity(a)<uniformity(b):violation(a)<violation(b);
        };
        const auto baseline=result.validationField.before;Result best=result;Json history=Json::array();
        for(int round=1;;++round) {
            history.push_back({{"round",round},{"after",result.report["after"]},{"accepted",result.report["accepted"]},{"critical_vertices",options.criticalVertices.size()},{"uniformity_score",uniformity(result)}});
            save(directory+"/round_"+QString::number(round)+"_TCP.txt",exportTrajectory(input,result.plan));
            save(directory+"/round_"+QString::number(round)+".json",QByteArray::fromStdString(result.report.dump(2)));
            if(better(result,best))best=result;
            if(round>=rounds)break;
            const auto& field=result.validationField.after;std::vector<size_t> ids(field.size());std::iota(ids.begin(),ids.end(),0);
            const size_t count=std::min<size_t>(1024,field.size());
            std::partial_sort(ids.begin(),ids.begin()+count,ids.end(),[&](size_t a,size_t b){return field[a]<field[b];});
            options.criticalVertices.insert(options.criticalVertices.end(),ids.begin(),ids.begin()+count);
            std::partial_sort(ids.begin(),ids.begin()+count,ids.end(),[&](size_t a,size_t b){return field[a]>field[b];});
            options.criticalVertices.insert(options.criticalVertices.end(),ids.begin(),ids.begin()+count);
            std::sort(options.criticalVertices.begin(),options.criticalVertices.end());options.criticalVertices.erase(std::unique(options.criticalVertices.begin(),options.criticalVertices.end()),options.criticalVertices.end());
            localUniformityMetrics(mesh,best.validationField.after,options,ctx,&options.criticalVertices);
            std::sort(options.criticalVertices.begin(),options.criticalVertices.end());options.criticalVertices.erase(std::unique(options.criticalVertices.begin(),options.criticalVertices.end()),options.criticalVertices.end());
            if(!best.report["accepted"].get<bool>())options.spreadPenalty*=4;
            options.initialTimes=best.plan.times;
            ctx.report(.01,"Refining full-model spatial uniformity and extrema, round "+std::to_string(round+1));
            result=optimize(mesh,input.plan,cfg,options,ctx);
            validateCoatingAnalysis(result,workpiece,input.plan,cfg,options,maximumCv,ctx,&baseline);
        }
        result=std::move(best);result.report["refinement_history"]=std::move(history);
    }
    auto& report=result.report;report["object_id"]=burnerId;report["model_sha256"]=hash(modelBytes).toStdString();report["trajectory_sha256"]=hash(trajectoryBytes).toStdString();report["prediction"]=pred;report["effective_kernel_parameters"]=cfg;report["negative_z"]=options.negativeZ;report["output_dir"]=directory.toStdString();report["model_triangles"]=mesh.triangles.size();report["minimum_allowed_speed_mm_s"]=options.minimumSpeed;report["maximum_allowed_speed_mm_s"]=options.maximumSpeed;
    report["spray_flags_source"]=input.metadata.is_object()&&input.metadata.contains("spray_execution")?"preserved source metadata":"No source flags; all intervals enabled, unchanged";
    ctx.check();
    if(!compareOnly) {
        const QString name=report["accepted"].get<bool>()?QStringLiteral("optimized_TCP.txt"):QStringLiteral("candidate_not_accepted_TCP.txt");const auto data=exportTrajectory(input,result.plan);
        // Reparse exported text: no geometric or process change may be hidden in IO.
        const auto reloaded=readPlan(data);if(reloaded.plan.poses.size()!=input.plan.poses.size())throw std::runtime_error("Export count changed.");
        for(size_t i=0;i<input.plan.poses.size();++i)if((reloaded.plan.poses[i].matrix()-input.plan.poses[i].matrix()).norm()>1e-12)throw std::runtime_error("Export changed a TCP pose.");
        if(reloaded.plan.spray!=input.plan.spray)throw std::runtime_error("Export changed spray flags.");
        save(directory+"/"+name,data);report["trajectory_file"]=name.toStdString();report["optimized_trajectory_sha256"]=hash(data).toStdString();
    }
    QByteArray csv;QTextStream stream(&csv,QIODevice::WriteOnly);stream.setLocale(QLocale::c());stream.setRealNumberPrecision(17);stream<<"interval_1based,length_mm,before_dt_s,after_dt_s,before_speed_mm_s,after_speed_mm_s\n";
    for(size_t i=1;i<input.plan.poses.size();++i){const double length=(input.plan.poses[i].translation()-input.plan.poses[i-1].translation()).norm(),old=input.plan.times[i]-input.plan.times[i-1],now=result.plan.times[i]-result.plan.times[i-1];stream<<i<<','<<length<<','<<old<<','<<now<<','<<length/old<<','<<length/now<<'\n';}stream.flush();save(directory+"/speed_before_after.csv",csv);
    csv.clear();QTextStream field(&csv,QIODevice::WriteOnly);field.setLocale(QLocale::c());field.setRealNumberPrecision(17);field<<"x_mm,y_mm,z_mm,vertex_weight,before_um,after_um\n";
    const auto& f=result.validationField;for(size_t i=0;i<f.positions.size();++i)field<<f.positions[i][0]<<','<<f.positions[i][1]<<','<<f.positions[i][2]<<','<<f.weights[i]<<','<<f.before[i]<<','<<f.after[i]<<'\n';field.flush();save(directory+"/thickness_before_after.csv",csv);
    graph(directory+"/thickness_comparison.png",result,input.plan);ctx.check();report["seconds"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count();save(directory+"/result.json",QByteArray::fromStdString(report.dump(2)));
    ctx.report(1,report["accepted"].get<bool>()?"Speed-only result passes full coating-analysis GPU requested thresholds":"Candidate not accepted: full coating-analysis GPU requested thresholds not met");return toQt(report);
}
}
