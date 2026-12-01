#include "RwsRemoteFeatureBridge.h"
#include "RwsPlanningGeometryPolicy.h"

#include "RobotViewport.h"
#include "SceneEntitySemantics.h"
#include "UserCoordinateFrame.h"
#include <QDateTime>
#include <QApplication>
#include <QComboBox>
#include <QDir>
#include <QDirIterator>
#include <QSet>
#include <QXmlStreamReader>
#include <QTemporaryDir>
#include <QCryptographicHash>
#include <SimulationProject/ProjectIo.h>
#include <SimulationProject/AssetResolver.h>
#include <NativePlanning/ProjectMotionPlanning/ExternalTrajectoryEvaluation.h>
#include <NativePlanning/ProjectMotionPlanning/TrajectoryOptimization.h>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <QTimer>
#include <QUuid>
#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <limits>
#include <NativePlanning/ProjectMotionPlanning/ExternalPlanningJson.h>
#include <atomic>
#include <thread>
#include <mutex>
#include <deque>

namespace {
QString text(const std::string& value) { return QString::fromStdString(value); }
QJsonObject poseJson(const simulation_project::TransformDesc& p)
{
    return {{"x", p.x}, {"y", p.y}, {"z", p.z},
        {"roll", p.roll}, {"pitch", p.pitch}, {"yaw", p.yaw}};
}
QJsonObject objectJson(const simulation_project::SceneObjectDesc& o, const simulation_project::ProjectDocument& document)
{
    const auto role = robot_qt_viewer::sceneObjectRole(document, o);
    QJsonObject result{{"id", text(o.id)}, {"name", text(o.name)}, {"source_path", text(o.sourcePath)},
        {"type", text(role)}, {"source_type", text(o.objectType)}, {"pose", poseJson(o.transform)},
        {"role", text(role)}, {"is_workpiece", role == "workpiece"}, {"is_tool", role == "tool"},
        {"collision_enabled", o.collisionEnabled}, {"frame", "world"}, {"angular_unit", "rad"}};
    if(const auto* attachment = robot_qt_viewer::objectAttachment(document, o.id)) {
        result["attachment_id"] = text(attachment->id);
        result["asset_id"] = text(attachment->assetId);
        for(const auto& mount : document.robotMounts)
            if(mount.id == attachment->mountFrameId) result["owner_robot_id"] = text(mount.robotId);
    } else result["owner_robot_id"] = QJsonValue();
    return result;
}
bool requiredBool(const QJsonObject& r, const char* key)
{
    if(!r.value(key).isBool()) throw std::runtime_error(std::string(key) + " must be boolean");
    return r.value(key).toBool();
}
QJsonArray detectorsJson(RobotViewport* viewport)
{
    QJsonArray result;
    for(const auto& d : viewport->collisionDetectors()) {
        const auto& n = d.nearest;
        const auto point = [](const ProjectScene::CollisionDetectorInfo::Vec3Info& v) {
            return QJsonArray{v.x, v.y, v.z};
        };
        QJsonArray contacts;
        for(const auto& c : d.contacts)
            contacts.append(QJsonObject{{"body_a", text(c.bodyA)}, {"body_b", text(c.bodyB)},
                {"position", point(c.position)}, {"normal", point(c.normal)}, {"penetration_depth", c.penetrationDepth}});
        QJsonValue distance;
        if(d.hasResult && std::isfinite(d.minDistance) && d.minDistance < std::numeric_limits<double>::max())
            distance = d.minDistance;
        result.append(QJsonObject{{"id", text(d.id)}, {"name", text(d.name)},
            {"enabled", d.enabled}, {"valid", d.valid}, {"error", text(d.errorMessage)},
            {"has_result", d.hasResult}, {"in_collision", d.inCollision}, {"min_distance", distance},
            {"configured_pair_count", double(d.includePairCount)}, {"effective_pair_count", double(d.effectiveIncludePairCount)},
            {"contacts", contacts}, {"nearest", QJsonObject{{"valid", n.valid}, {"state", text(n.state)},
                {"reason", text(n.reason)}, {"body_a", text(n.bodyA)}, {"body_b", text(n.bodyB)},
                {"point_a", n.valid ? QJsonValue(point(n.pointA)) : QJsonValue()},
                {"point_b", n.valid ? QJsonValue(point(n.pointB)) : QJsonValue()},
                {"distance", n.valid ? QJsonValue(n.distance) : QJsonValue()}}}});
    }
    return result;
}
}

RwsRemoteFeatureBridge::RwsRemoteFeatureBridge(RobotViewport* viewport, const QString& directory,
    const QString& transportSession, QObject* parent)
    : QObject(parent), viewport_(viewport), directory_(QDir(directory).absolutePath()),
      session_(transportSession)
{
}

struct RwsRemoteFeatureBridge::PlanningJob
{
    std::atomic<bool> cancel{false}, done{false};
    int localProbeSlot=-1;
    std::mutex mutex;
    std::string progress="Snapshot captured", result;
    // Independent entries avoid detaching/copying a large shared JSON array
    // every time a streamed candidate is appended or an old entry is removed.
    struct Event { QJsonObject value; std::size_t bytes; };
    std::deque<Event> events;
    std::size_t eventBytes=0;
    int eventSequence=0;
    QString candidateSnapshot;
    int candidateVersion=0,storedCandidateVersion=0;
    QString snapshotId=QUuid::createUuid().toString(QUuid::WithoutBraces);
    qint64 submittedMs=QDateTime::currentMSecsSinceEpoch();
    std::thread worker;
    ~PlanningJob() {cancel.store(true); if(worker.joinable()) worker.join();}
};
RwsRemoteFeatureBridge::~RwsRemoteFeatureBridge()
{
    for(auto& entry:planningJobs_) entry.second->cancel.store(true);
    planningJobs_.clear();

}

QJsonObject RwsRemoteFeatureBridge::executePlanning(const QJsonObject& request)
{
    const auto op=request.value("op").toString();
    if(op=="planning_submit") {
        if(planningJobs_.size()>=8) throw std::runtime_error("Forget a completed planning job before submitting another.");
        auto* scene=viewport_ ? viewport_->m_scene.get() : nullptr;
        if(!scene || !scene->isInitialized() || !viewport_->isValid()) throw std::runtime_error("No initialized scene to snapshot.");
        const bool fromFile=request.value("request_file").isString();
        if(fromFile==request.value("planning_request").isObject())
            throw std::runtime_error("Supply exactly one planning_request object or absolute request_file.");
        const QString requestFile=request.value("request_file").toString();
        if(fromFile && !QDir::isAbsolutePath(requestFile)) throw std::runtime_error("request_file must be absolute.");
        // Freeze request bytes before fingerprinting; worker consumes exactly these bytes.
        QByteArray requestBytes=QJsonDocument(request.value("planning_request").toObject()).toJson(QJsonDocument::Compact);
        if(fromFile){
            QFile file(requestFile);
            if(!file.open(QIODevice::ReadOnly))throw std::runtime_error("Cannot open planning request.");
            requestBytes=file.readAll();
            if(file.error()!=QFileDevice::NoError || requestBytes.size()!=file.size())
                throw std::runtime_error("Cannot completely read planning request (I/O or allocation failure).");
        }
        // No application-level byte cap. Qt/container and available memory limits
        // still apply; reject malformed/truncated JSON before creating any job.
        QJsonParseError parseError;
        const auto requestDocument=QJsonDocument::fromJson(requestBytes,&parseError);
        if(parseError.error!=QJsonParseError::NoError || !requestDocument.isObject())
            throw std::runtime_error(("Invalid planning request JSON: "+parseError.errorString()).toStdString());
        const auto frozenRequest=requestDocument.object();
        const auto probeOptions=frozenRequest.value("local_search_probe_v1").toObject();
        const int localSlot=probeOptions.isEmpty()?-1:probeOptions.value("slot").toInt(-1);
        if(!probeOptions.isEmpty() && (localSlot<0 || localSlot>=7 ||
            !frozenRequest.value("interior_probe_anchors").isArray() ||
            frozenRequest.contains("workpiece") || frozenRequest.contains("workpiece_collision_links")))
            throw std::runtime_error("Invalid fixed-scene SDK search lane");
        for(const auto& entry:planningJobs_)if(!entry.second->done.load() &&
            (localSlot<0 || entry.second->localProbeSlot<0 || entry.second->localProbeSlot==localSlot))
            throw std::runtime_error("A conflicting planning job is already running; cancel it or wait.");
        auto snapshot=scene->runtimeDocumentSnapshot();
        const auto basePath=scene->projectBasePath();
        // The GUI, not request JSON, owns this cache capability and its scene identity.
        static auto defaultCache=std::make_shared<rws_native_planning::CandidateValidationCache>();
        static std::map<int,std::shared_ptr<rws_native_planning::CandidateValidationCache>> localCaches;
        auto candidateCache=defaultCache;
        if(localSlot>=0) {
            auto& lane=localCaches[localSlot];
            if(!lane)lane=std::make_shared<rws_native_planning::CandidateValidationCache>();
            candidateCache=lane;
        }
        std::string cacheContext,geometryContext;
        try {
            QTemporaryDir temporary;
            const auto path=temporary.path()+"/scene.sys.json";
            auto identity=snapshot;
            identity.extensions.erase(std::remove_if(identity.extensions.begin(),identity.extensions.end(),[](const auto& e){
                return e.key.rfind("rws.trajectory.",0)==0 || e.key=="rws.active_trajectory" || e.key=="rws.accepted_trajectory";
            }),identity.extensions.end());
            std::string error;
            if(!temporary.isValid() || !simulation_project::saveProjectDocumentV3(std::filesystem::u8path(path.toUtf8().constData()),identity,&error))
                throw std::runtime_error("Cannot build cache scene identity");
            QFile file(path);
            if(!file.open(QIODevice::ReadOnly))throw std::runtime_error("Cannot read cache scene identity");
            const auto bytes=file.readAll();
            QCryptographicHash hash(QCryptographicHash::Sha256);hash.addData(bytes);hash.addData(session_.toUtf8());
            auto geometryIdentity=identity;
            const auto controlledRobot=frozenRequest.value("robot_id").toString().toStdString();
            QSet<QString> controlledJoints;
            for(const auto& value:frozenRequest.value("joint_names").toArray())if(value.isString())controlledJoints.insert(value.toString());
            const bool explicitStates=robot_qt_viewer::detail::hasExplicitPlanningStates(frozenRequest);
            bool geometryAllowed=explicitStates && !controlledRobot.empty() && controlledJoints.size()==6;
            bool foundRobot=false;
            if(geometryAllowed)for(auto& robot:geometryIdentity.robots)if(robot.id==controlledRobot){
                foundRobot=true;
                robot.initialJoints.erase(std::remove_if(robot.initialJoints.begin(),robot.initialJoints.end(),[&](const auto& j){return controlledJoints.contains(text(j.jointName));}),robot.initialJoints.end());
            }
            geometryAllowed=geometryAllowed && foundRobot;
            const auto geometryPath=temporary.path()+"/geometry.sys.json";
            if(!simulation_project::saveProjectDocumentV3(std::filesystem::u8path(geometryPath.toUtf8().constData()),geometryIdentity,&error))throw std::runtime_error("Cannot fingerprint planning geometry");
            QFile geometryFile(geometryPath);if(!geometryFile.open(QIODevice::ReadOnly))throw std::runtime_error("Cannot read geometry identity");
            QCryptographicHash geometryHash(QCryptographicHash::Sha256);geometryHash.addData(geometryFile.readAll());geometryHash.addData(session_.toUtf8());

            const auto context=simulation_project::AssetResolver::makeProjectContext(basePath,identity);
            QSet<QString> files;
            const auto add=[&](const std::string& reference,bool directory) {
                const auto resolved=simulation_project::AssetResolver::resolveProjectPath(context,reference);
                const QString name=QString::fromUtf8(resolved.generic_u8string().c_str());
                const QFileInfo info(name);
                if(!info.isFile() || info.isSymLink())throw std::runtime_error("Unresolved cache asset");
                files.insert(info.absoluteFilePath());
                if(directory) {
                    QFile robot(name);if(!robot.open(QIODevice::ReadOnly))throw std::runtime_error("Cannot inspect model dependencies");
                    if(info.suffix().toLower()!="urdf")throw std::runtime_error("Unknown model dependency format");
                    QXmlStreamReader xml(&robot);
                    while(!xml.atEnd()) {
                        xml.readNext();
                        if(xml.isStartElement() && xml.attributes().hasAttribute("filename")) {
                            const auto reference=xml.attributes().value("filename").toString();
                            const auto resolved=QFileInfo(QDir(info.absolutePath()).absoluteFilePath(reference)).canonicalFilePath();
                            if(resolved.isEmpty() || !resolved.startsWith(info.canonicalPath()+"/",Qt::CaseInsensitive))
                                throw std::runtime_error("External model dependency disables cache reuse");
                        }
                    }
                    if(xml.hasError())throw std::runtime_error("Cannot inspect model dependencies");
                    QDirIterator iterator(info.absolutePath(),QDir::Files|QDir::Dirs|QDir::NoDotAndDotDot,QDirIterator::Subdirectories);
                    while(iterator.hasNext()) {
                        iterator.next();const auto child=iterator.fileInfo();
                        if(child.isSymLink())throw std::runtime_error("Cache asset symlink");
                        if(child.isFile())files.insert(child.absoluteFilePath());
                    }
                }
            };
            for(const auto& robot:identity.robots)add(robot.sourcePath,true);
            for(const auto& object:identity.objects)if(object.collisionEnabled)add(object.sourcePath,false);
            for(const auto& asset:identity.attachmentAssets)if(!asset.visualPath.empty())add(asset.visualPath,false);
            for(const auto& override:identity.collision.robotOverrides) {
                if(!override.overridePath.empty())add(override.overridePath,false);
                for(const auto& element:override.elements)if(!element.meshPath.empty())add(element.meshPath,false);
            }
            for(const auto& override:identity.collision.objectOverrides) {
                if(!override.overridePath.empty())add(override.overridePath,false);
                for(const auto& element:override.elements)if(!element.meshPath.empty())add(element.meshPath,false);
            }
            // Unknown external collision proxies/asset libraries require fresh verification.
            if(!identity.assetStore.assets.empty() || !identity.assetStore.libraries.empty() || !identity.pointClouds.empty())
                throw std::runtime_error("External collision assets disable candidate reuse");
            auto sorted=files.values();std::sort(sorted.begin(),sorted.end());
            for(const auto& name:sorted) {
                QFile asset(name);if(!asset.open(QIODevice::ReadOnly))throw std::runtime_error("Cannot hash collision asset");
                hash.addData(name.toUtf8());geometryHash.addData(name.toUtf8());
                while(!asset.atEnd()){const auto chunk=asset.read(1024*1024);if(chunk.isEmpty() && asset.error()!=QFile::NoError)throw std::runtime_error("Asset read failed");hash.addData(chunk);geometryHash.addData(chunk);}
            }
            cacheContext=hash.result().toHex().toStdString();
            if(geometryAllowed)geometryContext=geometryHash.result().toHex().toStdString();
        } catch(const std::exception&) {
            std::lock_guard<std::mutex> lock(candidateCache->mutex);candidateCache->passed.clear();candidateCache->context.clear();
        }
        const auto inlineJson=requestBytes.toStdString();
        const auto id=QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString();
        auto job=std::make_shared<PlanningJob>();
        job->localProbeSlot=localSlot;
        // Seed defaults from the captured GUI state, not from the saved project.
        QJsonArray snapshotRobots;
        for(const auto& robot:snapshot.robots) {
            QJsonObject joints;
            for(const auto& joint:robot.initialJoints) joints.insert(text(joint.jointName),joint.value);
            snapshotRobots.append(QJsonObject{{"robot_id",text(robot.id)},{"joints",joints},{"base_pose",poseJson(robot.baseTransform)}});
        }
        QJsonArray snapshotObjects;
        for(const auto& object:snapshot.objects) snapshotObjects.append(objectJson(object, snapshot));
        planningJobs_.emplace(id,job);
        try {
            // Worker captures plain data only. It never references the bridge, viewport or GUI scene.
            job->worker=std::thread([job=job.get(),snapshot=std::move(snapshot),basePath,fromFile,requestFile,inlineJson,cacheContext,geometryContext,candidateCache]() {
                std::string result;
                try {
                    auto json=inlineJson;
                    auto requestBase=basePath;
                    if(fromFile) {
                        requestBase=std::filesystem::u8path(QFileInfo(requestFile).absolutePath().toUtf8().constData());
                    }
                    result=rws_native_planning::runExternalPlanningJson(snapshot,basePath,json,requestBase,
                        [job](){return job->cancel.load();},[job](const std::string& stage){
                            const bool oversized=stage.size()>1024*1024;
                            const auto parsed=oversized?QJsonDocument():QJsonDocument::fromJson(QByteArray::fromStdString(stage));
                            QJsonObject event=parsed.isObject()?parsed.object():QJsonObject{{"type","progress"},
                                {"message",oversized?QStringLiteral("Oversized progress event omitted; full data retained in report"):text(stage)}};
                            const auto eventBytes=(oversized?std::size_t(128):stage.size())+128;
                            // Parse outside the lock: status/cancel on the GUI
                            // thread must not wait for large event JSON parsing.
                            std::lock_guard<std::mutex> lock(job->mutex);
                            event["sequence"]=++job->eventSequence;
                            if(event.value("type").toString()=="trajectory_candidate_snapshot") {
                                job->candidateSnapshot=event.value("path").toString();++job->candidateVersion;
                            }
                            // Progress is bounded; complete candidate data stays in the report.
                            if(eventBytes<=1024*1024) {
                                job->events.push_back({std::move(event),eventBytes});
                                job->eventBytes+=eventBytes;
                            }
                            while(job->events.size()>2048 || job->eventBytes>8*1024*1024) {
                                job->eventBytes-=job->events.front().bytes;
                                job->events.pop_front();
                            }
                            if(!parsed.isObject()) job->progress=oversized?"Oversized progress event omitted":stage;
                        },candidateCache,cacheContext,geometryContext);
                } catch(const std::exception& e) {
                    result=QJsonDocument(QJsonObject{{"success",false},{"error",QString::fromUtf8(e.what())}}).toJson(QJsonDocument::Compact).toStdString();
                }
                if(job->cancel.load() || result.find("\"error\"")!=std::string::npos) {
                    std::lock_guard<std::mutex> cacheLock(candidateCache->mutex);candidateCache->passed.clear();candidateCache->context.clear();
                }
                {
                    std::lock_guard<std::mutex> lock(job->mutex);
                    if(job->cancel.load()) result=QJsonDocument(QJsonObject{{"success",false},{"cancelled",true}}).toJson(QJsonDocument::Compact).toStdString();
                    job->result=std::move(result); job->progress="Finished";
                }
                job->done.store(true);
            });
        } catch(...) {planningJobs_.erase(id); throw;}
        return {{"job_id",text(id)},{"snapshot_id",job->snapshotId},{"submitted_ms",double(job->submittedMs)},
            {"snapshot_robots",snapshotRobots},{"snapshot_objects",snapshotObjects},{"state","running"}};
    }
    const auto id=request.value("job_id").toString().toStdString();
    const auto found=planningJobs_.find(id);
    if(found==planningJobs_.end()) throw std::runtime_error("Unknown planning job_id.");
    const auto job=found->second;
    if(op=="planning_cancel") {if(!job->done.load()) job->cancel.store(true);}
    else if(op=="planning_forget") {
        if(!job->done.load()) throw std::runtime_error("Cancel and wait for completion before forgetting a job.");
        planningJobs_.erase(found); return {{"forgotten",true}};
    } else if(op!="planning_status" && op!="planning_result") throw std::runtime_error("Unknown planning operation.");
    const bool done=job->done.load();
    std::unique_lock<std::mutex> lock(job->mutex,std::defer_lock);
    if(op=="planning_result")lock.lock();
    else lock.try_lock();
    if(!lock.owns_lock()) {
        // A busy poll is not completion. Do not advance the event cursor; the
        // next read retrieves exactly the same unread events and final report.
        return {{"job_id",text(id)},{"snapshot_id",job->snapshotId},
            {"done",false},{"cancel_requested",job->cancel.load()},
            {"state",job->cancel.load()?"cancelling":"running"},
            {"progress","Publishing native progress"},{"events",QJsonArray()},
            {"latest_sequence",request.value("after_sequence").toInt(0)},
            {"status_busy",true}};
    }
    QJsonObject status{{"job_id",text(id)},{"snapshot_id",job->snapshotId},{"done",done},
        {"cancel_requested",job->cancel.load()},{"progress",text(job->progress)},
        {"state",done?"completed":(job->cancel.load()?"cancelling":"running")}};
    const int after=request.value("after_sequence").toInt(0);
    QJsonArray events;
    std::size_t responseBytes=0;
    for(const auto& e:job->events) {
        if(e.value.value("sequence").toInt()<=after) continue;
        if(events.size()>=16 || (!events.isEmpty() && responseBytes+e.bytes>1024*1024)) break;
        events.append(e.value); responseBytes+=e.bytes;
    }
    status["events"]=events;
    status["latest_sequence"]=job->eventSequence;
    status["first_available_sequence"]=job->events.empty()?job->eventSequence+1:job->events.front().value.value("sequence").toInt();
    if(viewport_ && viewport_->isValid() && viewport_->m_scene && viewport_->m_scene->isInitialized() &&
       !job->cancel.load() && job->candidateVersion>job->storedCandidateVersion && !job->candidateSnapshot.isEmpty()) {
        const auto path=job->candidateSnapshot;const auto version=job->candidateVersion;
        lock.unlock();
        QFile file(path);
        if(file.open(QIODevice::ReadOnly)) {
            try {
                const auto snapshotBytes=file.readAll();
                file.close(); // Release the Windows replacement lock before parsing or scene persistence.
                const auto bytes=rws_native_planning::importTrajectoryCandidateArchive(snapshotBytes.toStdString());
                auto record=QJsonDocument::fromJson(QByteArray::fromStdString(bytes)).object();
                record["library_id"]=job->snapshotId+"-free";record["name"]="free.oringe.txt";record["display_name"]="free.oringe.txt";
                QString error;
                if(!viewport_->loadTrajectoryRecord(record,error,false) || (commitSceneChanges && !commitSceneChanges(error)))throw std::runtime_error(error.toStdString());
                job->storedCandidateVersion=version;status["candidate_trajectory_id"]=record["library_id"];
            }catch(const std::exception& e){status["candidate_sync_error"]=QString::fromUtf8(e.what());}
        }
        lock.lock();
    }
    if(op=="planning_result" && done && request.contains("result_file")) {
        const auto path=request.value("result_file").toString();
        if(!QDir::isAbsolutePath(path)) throw std::runtime_error("result_file must be absolute");
        QSaveFile file(path);
        if(!file.open(QIODevice::WriteOnly) || file.write(QByteArray::fromStdString(job->result))<0 || !file.commit())
            throw std::runtime_error("Cannot export planning report");
        status["report_file"]=path;
        return status;
    }
    if(op=="planning_result" && done) {
        const auto result=QJsonDocument::fromJson(QByteArray::fromStdString(job->result));
        if(!result.isObject()) throw std::runtime_error("Invalid planning result.");
        status.insert("report",result.object());
    }
    return status;
}





void RwsRemoteFeatureBridge::write(const QString& path, const QJsonObject& object)
{
    QSaveFile file(path);
    const auto bytes = QJsonDocument(object).toJson(QJsonDocument::Compact);
    if(!file.open(QIODevice::WriteOnly) || file.write(bytes) != bytes.size() || !file.commit())
        throw std::runtime_error("RWS SDK response write failed");
}
QJsonObject RwsRemoteFeatureBridge::execute(const QJsonObject& request)
{
    const auto op = request.value("op").toString();
    if(op.startsWith("planning_")) return executePlanning(request);
    auto* scene = viewport_ ? viewport_->m_scene.get() : nullptr;
    const bool ready = scene && scene->isInitialized() && viewport_->isValid();
    if(op == "ping") return {{"protocol",1},{"session",session_},{"scene_ready",ready}};
    if(!ready) throw std::runtime_error("RWS scene is not ready. Open a valid project and retry.");
    if(op == "virtual_baffles") return QJsonDocument::fromJson(QByteArray::fromStdString(viewport_->virtualBaffleStatus())).object();
    if(op == "set_virtual_baffles_visible") {
        viewport_->setVirtualBafflesVisible(requiredBool(request,"visible"));
        return QJsonDocument::fromJson(QByteArray::fromStdString(viewport_->virtualBaffleStatus())).object();
    }
    if(op == "tcp_trace_state" || op == "set_tcp_trace_visible" || op == "clear_tcp_trace" || op == "set_trajectory_interpolation") {
        auto* interpolation=viewport_->window()->findChild<QComboBox*>("nativeRobotRunInterpolationMode");
        if(op=="set_trajectory_interpolation") {
            const auto mode=request.value("mode").toString();
            if(mode!="linear" && mode!="cnt" && mode!="CNTv1" && mode!="CNTv2")
                throw std::runtime_error("Interpolation mode must be linear, CNTv1 or CNTv2");
            if(!interpolation)throw std::runtime_error("Trajectory interpolation control unavailable");
            if(!interpolation->isEnabled())throw std::runtime_error("Stop trajectory preparation/playback before changing interpolation");
            const int index=interpolation->findData(mode=="cnt"?QStringLiteral("CNTv1"):mode);
            if(index<0)throw std::runtime_error("Unsupported interpolation mode");
            interpolation->setCurrentIndex(index); // Synchronously invalidates prepared playback and rebuilds preview.
        }
        if(op == "set_tcp_trace_visible") {
            const auto robot=request.value("robot_id").toString();
            const bool visible=requiredBool(request,"visible");
            Eigen::Isometry3d tcp;
            if(visible && (robot.isEmpty() || !scene->endEffectorWorldTransform(robot.toStdString(),tcp)))
                throw std::runtime_error("Selected robot TCP is unavailable");
            viewport_->setEndEffectorTraceVisible(robot,visible);
        } else if(op == "clear_tcp_trace") viewport_->clearEndEffectorTrace();
        auto state=viewport_->endEffectorTraceState();state["session"]=session_;
        if(interpolation) {
            state["interpolation"]=interpolation->currentData().toString();
            state["interpolation_available"]=true;
            state["interpolation_busy"]=!interpolation->isEnabled();
            state["interpolation_revision"]=interpolation->property("interpolationRevision").toDouble();
        }
        return state;
    }
    if(op == "preview_joints") {
        const auto id=request.value("robot_id").toString().toStdString();
        std::vector<std::string> names; std::vector<double> values;
        const auto n=request.value("joint_names").toArray(), q=request.value("q_rad").toArray();
        if(!id.empty()) {
            if(n.isEmpty() || n.size()!=q.size()) throw std::runtime_error("Invalid preview joints");
            for(int i=0;i<n.size();++i) {
                double original=0;
                if(!n[i].isString() || !q[i].isDouble() || !std::isfinite(q[i].toDouble()) ||
                   !scene->robotJointValue(id,n[i].toString().toStdString(),original)) throw std::runtime_error("Unknown preview joint");
                names.push_back(n[i].toString().toStdString());values.push_back(q[i].toDouble());
            }
        }
        const auto traceRun=request.value("trace_run_id").toString();
        if(!id.empty() && !traceRun.isEmpty() && viewport_->property("tcpTracePreviewRun").toString()!=traceRun) {
            viewport_->clearEndEffectorTrace();
            viewport_->setProperty("tcpTracePreviewRun",traceRun);
        }
        // Sample the accepted preview joints through an isolated FK snapshot.
        // Minimized/hidden windows may not paint, but playback must still leave
        // its TCP trace without changing saved joints or depending on repaint.
        if(!id.empty()) scene->appendEndEffectorTraceJointPath(id,names,{values});
        viewport_->m_sdkPreviewRobot=id;viewport_->m_sdkPreviewNames=names;viewport_->m_sdkPreviewValues=values;
        viewport_->m_sdkPreviewExpiry=RobotViewport::Clock::now()+std::chrono::seconds(2);
        viewport_->update();
        return {{"preview_only",true},{"enabled",!id.empty()}};
    }
    if(op == "export_scene") {
        const auto path=request.value("path").toString();
        if(!QDir::isAbsolutePath(path)) throw std::runtime_error("Absolute output path required");
        auto document=scene->runtimeDocumentSnapshot();
        const auto context=simulation_project::AssetResolver::makeProjectContext(scene->projectBasePath(),document);
        const auto absolute=[&](std::string& p) {
            if(!p.empty()) p=simulation_project::AssetResolver::resolveProjectPath(context,p).generic_u8string();
        };
        for(auto& r:document.robots) absolute(r.sourcePath);
        for(auto& o:document.objects) absolute(o.sourcePath);
        for(auto& a:document.attachmentAssets) absolute(a.visualPath);
        std::string error;
        if(!simulation_project::saveProjectDocumentV3(std::filesystem::u8path(path.toUtf8().constData()),document,&error)) throw std::runtime_error(error);
        return {{"path",path},{"saved",true}};
    }
    if(op == "preview_spray_direction") {
        QString error;
        if(!viewport_->previewSprayDirection(request.value("trajectory").toObject(),error))throw std::runtime_error(error.toStdString());
        return {{"shown",true}};
    }
    if(op == "preview_trajectory_barrier") return {{"drained",true}};
    if(op == "preview_trajectory") {
        QString error;
        const auto path=request.value("path").toString();
        if(!QDir::isAbsolutePath(path)) throw std::runtime_error("Absolute trajectory preview path required");
        QFile file(path);
        if(!file.open(QIODevice::ReadOnly) || file.size()>64*1024*1024) throw std::runtime_error("Cannot read accepted trajectory preview");
        const auto document=QJsonDocument::fromJson(file.readAll());
        if(!document.isObject()) throw std::runtime_error("Invalid accepted trajectory preview");
        const auto trajectory=document.object();
        const auto guard=trajectory.value("_preview_guard").toObject();
        const auto guardPath=guard.value("path").toString();
        if(!QDir::isAbsolutePath(guardPath)) throw std::runtime_error("Missing preview cancellation guard");
        QFile guardFile(guardPath);
        if(!guardFile.open(QIODevice::ReadOnly) || guardFile.size()>4096) return {{"shown",false},{"revoked",true}};
        const auto current=QJsonDocument::fromJson(guardFile.readAll()).object();
        const auto token=guard.value("token").toString();
        if(token.isEmpty() || current.value("token").toString()!=token ||
            guard.value("expires_ms").toDouble()<QDateTime::currentMSecsSinceEpoch())
            return {{"shown",false},{"revoked",true}};
        if(!viewport_->renderTrajectoryRecord(trajectory,error)) throw std::runtime_error(error.toStdString());
        return {{"shown",true},{"preview_only",true},{"point_count",trajectory.value("points").toArray().size()}};
    }
    if(op == "load_trajectory_preview") {
        const auto path=request.value("path").toString();
        if(!QDir::isAbsolutePath(path)) throw std::runtime_error("Absolute trajectory path required");
        QFile file(path);
        if(!file.open(QIODevice::ReadOnly) || file.size()>64*1024*1024) throw std::runtime_error("Cannot read trajectory preview");
        const auto bytes=file.readAll(); const auto json=QJsonDocument::fromJson(bytes);
        if(!json.isObject()) throw std::runtime_error("Invalid trajectory JSON");
        auto trajectory=json.object();
        if(trajectory.value("library_id").toString().isEmpty())
            trajectory["library_id"]=QUuid::createUuid().toString(QUuid::WithoutBraces);
        QString error;
        if(!viewport_->loadTrajectoryRecord(trajectory,error)) throw std::runtime_error(error.toStdString());
        if(commitSceneChanges && !commitSceneChanges(error)) throw std::runtime_error(error.toStdString());
        // Document subscribers may refresh other workbench previews during commit.
        // Restore the selected SDK path after that notification before acknowledging it.
        const auto selected=trajectory.value("library_id").toString();
        if(!selected.isEmpty() && !viewport_->showStoredTrajectory(selected,error))
            throw std::runtime_error(error.toStdString());
        const auto preview=viewport_->trajectoryPreviewPoints();
        if(preview.empty())throw std::runtime_error("Applied trajectory preview is empty after commit");
        QJsonArray firstWorld;
        if(!preview.empty())firstWorld={preview.front().positionX,preview.front().positionY,preview.front().positionZ};
        return {{"loaded",true},{"point_count",trajectory.value("points").toArray().size()},
            {"frame",trajectory.value("frame")},{"library_id",selected},{"first_world_position_m",firstWorld},
            {"sha256",QString::fromLatin1(QCryptographicHash::hash(bytes,QCryptographicHash::Sha256).toHex())},{"preview_only",true}};
    }
    if(op=="trajectories" || op=="get_trajectory" || op=="show_trajectory" || op=="hide_trajectory" || op=="delete_trajectory") {
        const auto id=request.value("trajectory_id").toString();
        if(op=="show_trajectory") {
            QString error;
            if(!viewport_->showStoredTrajectory(id,error) || (commitTrajectoryVisibility && !commitTrajectoryVisibility(error)))
                throw std::runtime_error(error.toStdString());
            return {{"shown",true}};
        }
        if(op=="hide_trajectory") {
            QString error;
            if(!viewport_->hideStoredTrajectory(id,error) || (commitTrajectoryVisibility && !commitTrajectoryVisibility(error)))
                throw std::runtime_error(error.toStdString());
            return {{"hidden",true},{"trajectory_id",id}};
        }
        if(op=="delete_trajectory") {
            QString error;
            if(!viewport_->deleteStoredTrajectory(id,error) || (commitSceneChanges && !commitSceneChanges(error)))
                throw std::runtime_error(error.toStdString());
            return {{"deleted",true},{"trajectory_id",id}};
        }
        const auto document=scene->runtimeDocumentSnapshot();
        QString active;bool hidden=false;
        for(const auto& ext:document.extensions) if(ext.key=="rws.active_trajectory") {
            const auto state=QJsonDocument::fromJson(QByteArray::fromStdString(ext.serializedPayload)).object();
            active=state.value("id").toString();hidden=state.value("hidden").toBool();
        }
        QJsonArray records;
        for(const auto& ext:document.extensions) if(ext.key.rfind("rws.trajectory.",0)==0) {
            auto record=QJsonDocument::fromJson(QByteArray::fromStdString(ext.serializedPayload)).object();
            if(op=="get_trajectory" && record.value("library_id").toString()==id) return record;
            const auto count=record.value("points").toArray().size();
            record.remove("points");record.remove("exports");record.remove("candidate_layers");record.remove("joint_points");record["point_count"]=count;record["active"]=record.value("library_id").toString()==active;record["visible"]=record.value("active").toBool() && !hidden;records.push_back(record);
        }
        if(op=="get_trajectory") throw std::runtime_error("Trajectory not found");
        return {{"trajectories",records}};
    }

    if(op != "robots" && op != "get_joints" && op != "set_joints") return executeScene(request);
    const auto robotId = request.value("robot_id").toString().toStdString();
    const auto& catalog = scene->robotLinks();
    if(op == "robots") {
        QJsonArray robots;
        for(const auto& robot : catalog) {
            QJsonArray links, joints;
            for(const auto& link : robot.links) links.append(QString::fromStdString(link));
            for(const auto& joint : robot.movableJoints)
                joints.append(QJsonObject{{"name", QString::fromStdString(joint.jointName)},
                    {"type", QString::fromStdString(joint.jointType)}});
            robots.append(QJsonObject{{"id", QString::fromStdString(robot.robotId)},
                {"name", QString::fromStdString(robot.robotName)}, {"links", links}, {"joints", joints}});
        }
        return {{"robots", robots}};
    }
    const auto robot = std::find_if(catalog.begin(), catalog.end(),
        [&](const ProjectScene::RobotLinkGroup& r) { return r.robotId == robotId; });
    if(robot == catalog.end()) throw std::runtime_error("Unknown robot_id");
    if(op == "set_joints") {
        const auto values = request.value("values");
        if(!values.isObject() || values.toObject().isEmpty())
            throw std::runtime_error("values must be a nonempty joint-name to number object");
        std::vector<std::string> names;
        std::vector<double> positions;
        const auto object = values.toObject();
        for(auto it = object.begin(); it != object.end(); ++it) {
            const auto name = it.key().toStdString();
            const auto joint = std::find_if(robot->movableJoints.begin(), robot->movableJoints.end(),
                [&](const ProjectScene::RobotJointInfo& j) { return j.jointName == name; });
            if(joint == robot->movableJoints.end() || !it.value().isDouble() || !std::isfinite(it.value().toDouble()))
                throw std::runtime_error("Unknown movable joint or invalid numeric value");
            names.push_back(name);
            positions.push_back(it.value().toDouble());
        }
        if(!viewport_->setRobotJointValues(QString::fromStdString(robotId), names, positions))
            throw std::runtime_error("Joint update rejected; read state before retrying");
    } else if(op != "get_joints") throw std::runtime_error("Unknown operation");
    QJsonArray joints;
    for(const auto& joint : robot->movableJoints) {
        bool ok = false;
        const double value = viewport_->robotJointValue(QString::fromStdString(robotId),
            QString::fromStdString(joint.jointName), &ok);
        if(!ok || !std::isfinite(value)) throw std::runtime_error("Joint readback failed");
        joints.append(QJsonObject{{"name", QString::fromStdString(joint.jointName)},
            {"type", QString::fromStdString(joint.jointType)}, {"value", value}});
    }
    return {{"robot_id", QString::fromStdString(robotId)}, {"angular_unit", "rad"}, {"joints", joints}};
}

QJsonObject RwsRemoteFeatureBridge::executeScene(const QJsonObject& request)
{
    auto* scene = viewport_->m_scene.get();
    auto document = scene->runtimeDocumentSnapshot();
    const auto op = request.value("op").toString();
    const auto actualObjectJson = [&](const simulation_project::SceneObjectDesc& object) {
        auto result = objectJson(object, document);
        if(robot_qt_viewer::belongsToUserFrame(document,object)) {
            result["parent_frame"]="user";
            result["user_pose"]=poseJson(robot_qt_viewer::coordinatePose(
                robot_qt_viewer::coordinateTransform(robot_qt_viewer::userCoordinateFrame(document)).inverse()*
                robot_qt_viewer::coordinateTransform(object.transform)));
        }
        if(const auto* attachment = robot_qt_viewer::objectAttachment(document, object.id)) {
            simulation_project::TransformDesc visual, tcp;
            if(scene->mountedAttachmentPoses(attachment->id, visual, tcp)) result["pose"] = poseJson(visual);
        }
        return result;
    };
    if(op == "scene_signature") {
        QTemporaryDir temporary;
        if(!temporary.isValid()) throw std::runtime_error("Cannot snapshot scene signature");
        const auto path=temporary.path()+"/scene.sys.json";
        std::string error;
        auto snapshot=scene->runtimeDocumentSnapshot();
        snapshot.extensions.erase(std::remove_if(snapshot.extensions.begin(),snapshot.extensions.end(),[](const auto& e) {
            return e.key.rfind("rws.trajectory.",0)==0 || e.key=="rws.active_trajectory" || e.key=="rws.accepted_trajectory";
        }),snapshot.extensions.end());
        if(!simulation_project::saveProjectDocumentV3(std::filesystem::u8path(path.toUtf8().constData()),snapshot,&error))
            throw std::runtime_error(error);
        QFile file(path);
        if(!file.open(QIODevice::ReadOnly)) throw std::runtime_error("Cannot read scene signature");
        QCryptographicHash hash(QCryptographicHash::Sha256); hash.addData(file.readAll());
        const auto assetContext=simulation_project::AssetResolver::makeProjectContext(scene->projectBasePath(),snapshot);
        const auto assetStamp=[&](const std::string& source) {
            if(source.empty()) return;
            const auto assetPath=simulation_project::AssetResolver::resolveProjectPath(assetContext,source);
            const QFileInfo info(QString::fromUtf8(assetPath.generic_u8string().c_str()));
            hash.addData(info.absoluteFilePath().toUtf8());
            hash.addData(QByteArray::number(info.size())); hash.addData(QByteArray::number(info.lastModified().toMSecsSinceEpoch()));
        };
        for(const auto& r:snapshot.robots) {
            assetStamp(r.sourcePath);
            assetStamp(r.sourcePath+".joint-coupling.json");
        }
        for(const auto& o:snapshot.objects) assetStamp(o.sourcePath);
        for(const auto& a:snapshot.attachmentAssets) assetStamp(a.visualPath);
        return {{"sha256",QString::fromLatin1(hash.result().toHex())},{"session",session_}};
    }
    if(op == "get_user_frame" || op == "set_user_frame") {
        auto pose=robot_qt_viewer::userCoordinateFrame(document);
        if(op == "set_user_frame") {
            if(!request.value("pose").isObject() || request.value("pose").toObject().isEmpty())
                throw std::runtime_error("pose must be a nonempty object");
            const auto input=request.value("pose").toObject();
            for(auto it=input.begin();it!=input.end();++it) {
                if(!it.value().isDouble() || !std::isfinite(it.value().toDouble()))
                    throw std::runtime_error("Pose values must be finite numbers");
                const auto key=it.key();
                double* field=key=="x"?&pose.x:key=="y"?&pose.y:key=="z"?&pose.z:
                    key=="roll"?&pose.roll:key=="pitch"?&pose.pitch:key=="yaw"?&pose.yaw:nullptr;
                if(!field) throw std::runtime_error("Unknown pose component");
                *field=it.value().toDouble();
            }
            QString error;
            if(!setUserFrame || !setUserFrame(pose,error))
                throw std::runtime_error(error.isEmpty()?"User frame update unavailable":error.toStdString());
        }
        return {{"id","user"},{"frame","world"},{"pose",poseJson(pose)},
            {"linear_unit","m"},{"angular_unit","rad"}};
    }
    if(op == "objects" || op == "workpieces") {
        if(request.contains("include_tools") && !request.value("include_tools").isBool())
            throw std::runtime_error("include_tools must be boolean");
        const bool includeTools = request.value("include_tools").toBool(false);
        QJsonArray objects;
        for(const auto& object : document.objects) {
            const auto role = robot_qt_viewer::sceneObjectRole(document, object);
            if(op == "workpieces" ? role != "workpiece" : (!includeTools && role == "tool")) continue;
            objects.append(actualObjectJson(object));
        }
        return {{op == "workpieces" ? "workpieces" : "objects", objects}};
    }
    if(op == "tools") {
        QJsonArray tools;
        for(const auto& attachment : document.mountedAttachments) {
            const auto asset = std::find_if(document.attachmentAssets.begin(), document.attachmentAssets.end(),
                [&](const auto& value) { return value.id == attachment.assetId; });
            if(asset == document.attachmentAssets.end() || robot_qt_viewer::attachmentRole(*asset) != "tool") continue;
            QJsonObject tool{{"id", text(attachment.id)}, {"name", text(attachment.name)}, {"role", "tool"},
                {"is_workpiece", false}, {"asset_id", text(asset->id)}, {"source_object_id", text(attachment.sourceObjectId)},
                {"mount_id", text(attachment.mountFrameId)}, {"enabled", attachment.enabled}, {"visible", attachment.visible},
                {"has_tcp", false},
                {"linear_unit", "m"}, {"angular_unit", "rad"}, {"frame", "world"}};
            for(const auto& mount : document.robotMounts) if(mount.id == attachment.mountFrameId) {
                tool["owner_robot_id"] = text(mount.robotId); tool["parent_link"] = text(mount.linkName);
            }
            const simulation_project::AttachmentFunctionalFrameDesc* selectedTcp=nullptr;
            int tcpCount=0, primaryCount=0;
            for(const auto& frame:asset->functionalFrames) if(frame.frameType=="tcp") {
                ++tcpCount; if(!selectedTcp || frame.primary) selectedTcp=&frame;
                if(frame.primary) ++primaryCount;
            }
            if(selectedTcp && primaryCount<=1 && (tcpCount==1 || primaryCount==1)) {
                tool["has_tcp"]=true; tool["tcp_asset_local"]=poseJson(selectedTcp->assetMountToFrame);
            }
            simulation_project::TransformDesc visual, tcp;
            if(scene->mountedAttachmentPoses(attachment.id, visual, tcp)) {
                tool["pose"] = poseJson(visual); tool["tcp_world"] = poseJson(tcp);
            }
            tools.append(tool);
        }
        return {{"tools", tools}};
    }
    if(op == "get_object_pose" || op == "set_object_pose") {
        const auto id = request.value("object_id").toString().toStdString();
        auto object = std::find_if(document.objects.begin(), document.objects.end(),
            [&](const simulation_project::SceneObjectDesc& o) { return o.id == id; });
        if(object == document.objects.end()) throw std::runtime_error("Unknown object_id");
        const auto reference=request.value("frame").toString("world");
        if(reference!="world" && reference!="user") throw std::runtime_error("frame must be world or user");
        if(reference=="user" && !robot_qt_viewer::belongsToUserFrame(document,*object))
            throw std::runtime_error("Object does not belong to user frame");
        const auto worldFromUser=robot_qt_viewer::coordinateTransform(robot_qt_viewer::userCoordinateFrame(document));
        if(op == "set_object_pose") {
            if(robot_qt_viewer::objectAttachment(document, id))
                throw std::runtime_error("Object is robot-mounted; change the robot joints or attachment offset instead");
            if(!request.value("pose").isObject()) throw std::runtime_error("pose must be an object");
            const auto input = request.value("pose").toObject();
            if(input.isEmpty()) throw std::runtime_error("pose must not be empty");
            auto pose = object->transform;
            if(reference=="user") pose=robot_qt_viewer::coordinatePose(worldFromUser.inverse()*robot_qt_viewer::coordinateTransform(pose));
            for(auto it = input.begin(); it != input.end(); ++it) {
                if(!it.value().isDouble() || !std::isfinite(it.value().toDouble()))
                    throw std::runtime_error("Pose values must be finite numbers");
                const auto key = it.key();
                double* target = key == "x" ? &pose.x : key == "y" ? &pose.y : key == "z" ? &pose.z :
                    key == "roll" ? &pose.roll : key == "pitch" ? &pose.pitch : key == "yaw" ? &pose.yaw : nullptr;
                if(!target) throw std::runtime_error("Unknown pose component");
                *target = it.value().toDouble();
            }
            if(reference=="user") pose=robot_qt_viewer::coordinatePose(worldFromUser*robot_qt_viewer::coordinateTransform(pose));
            if(!viewport_->setSceneObjectTransform(text(id), pose)) throw std::runtime_error("Object pose update rejected");
            const auto actual = scene->runtimeDocumentSnapshot();
            for(const auto& o : actual.objects) if(o.id == id) {
                auto result=objectJson(o,actual);
                if(reference=="user") result["pose"]=poseJson(robot_qt_viewer::coordinatePose(worldFromUser.inverse()*robot_qt_viewer::coordinateTransform(o.transform)));
                result["frame"]=reference;
                return result;
            }
            throw std::runtime_error("Object disappeared after update");
        }
        auto result=actualObjectJson(*object);
        if(reference=="user") { result["pose"]=result["user_pose"]; result["frame"]="user"; }
        return result;
    }
    if(op == "set_collision_enabled") {
        const bool enabled = requiredBool(request, "enabled");
        viewport_->setCollisionQueriesEnabled(enabled);
        if(viewport_->collisionQueriesEnabled() != enabled) throw std::runtime_error("Collision runtime unavailable");
        return {{"enabled", enabled}};
    }
    if(op == "configure_detector") {
        const auto id = request.value("detector_id").toString().toStdString();
        if(id.empty()) throw std::runtime_error("detector_id is required");
        simulation_project::CollisionSelectionSetDesc a, b;
        a.id = id + "_A"; b.id = id + "_B";
        a.name = a.id; b.name = b.id;
        const auto parse = [&](const char* key, simulation_project::CollisionSelectionSetDesc& set) {
            if(!request.value(key).isArray() || request.value(key).toArray().isEmpty())
                throw std::runtime_error(std::string(key) + " must be a nonempty endpoint array");
            for(const auto& value : request.value(key).toArray()) {
                if(!value.isObject()) throw std::runtime_error("Endpoint must be an object");
                const auto e = value.toObject();
                simulation_project::CollisionSelectionSetMemberDesc member;
                member.robotId = e.value("robot_id").toString().toStdString();
                member.linkName = e.value("link_name").toString().toStdString();
                member.objectId = e.value("object_id").toString().toStdString();
                member.attachmentId = e.value("attachment_id").toString().toStdString();
                if(!member.attachmentId.empty()) {
                    if(e.size() != 1) throw std::runtime_error("Use attachment_id alone");
                    auto attachment = std::find_if(document.mountedAttachments.begin(), document.mountedAttachments.end(),
                        [&](const auto& value) { return value.id == member.attachmentId; });
                    if(attachment == document.mountedAttachments.end()) throw std::runtime_error("Unknown attachment endpoint");
                    if(!attachment->enabled) throw std::runtime_error("Attachment endpoint is disabled");
                    const auto asset = std::find_if(document.attachmentAssets.begin(), document.attachmentAssets.end(),
                        [&](const auto& value) { return value.id == attachment->assetId; });
                    if(asset == document.attachmentAssets.end()) throw std::runtime_error("Attachment asset not found");
                    set.members.push_back(member);
                    continue;
                }
                if(e.size() != (member.robotId.empty() ? 1 : 2) ||
                    (member.robotId.empty() == member.objectId.empty())) throw std::runtime_error("Use robot_id + link_name OR object_id");
                if(!member.robotId.empty()) {
                    const auto& catalog = scene->robotLinks();
                    const auto r = std::find_if(catalog.begin(), catalog.end(), [&](const ProjectScene::RobotLinkGroup& r) { return r.robotId == member.robotId; });
                    if(r == catalog.end() || std::find(r->links.begin(), r->links.end(), member.linkName) == r->links.end())
                        throw std::runtime_error("Unknown robot/link endpoint");
                    for(auto& desc : document.robots) if(desc.id == member.robotId) desc.collisionEnabled = true;
                } else {
                    auto o = std::find_if(document.objects.begin(), document.objects.end(), [&](const simulation_project::SceneObjectDesc& o) { return o.id == member.objectId; });
                    if(o == document.objects.end()) throw std::runtime_error("Unknown object endpoint");
                    o->collisionEnabled = true;
                }
                set.members.push_back(member);
            }
        };
        parse("endpoints_a", a); parse("endpoints_b", b);
        // Do not overwrite selection sets owned by an unrelated detector.
        for(const auto& detector : document.collision.detectors)
            if(detector.id != id && (detector.selectionSetAId == a.id || detector.selectionSetBId == a.id ||
                detector.selectionSetAId == b.id || detector.selectionSetBId == b.id))
                throw std::runtime_error("Selection set ID belongs to another detector");
        for(const auto& set : {a, b}) {
            auto it = std::find_if(document.collision.selectionSets.begin(), document.collision.selectionSets.end(),
                [&](const simulation_project::CollisionSelectionSetDesc& s) { return s.id == set.id; });
            if(it == document.collision.selectionSets.end()) document.collision.selectionSets.push_back(set);
            else *it = set;
        }
        simulation_project::CollisionDetectorDesc detector;
        detector.id = id; detector.name = id; detector.type = "SelectedObjects";
        detector.queryPolicy = "BetweenSets"; detector.selectionSetAId = a.id; detector.selectionSetBId = b.id;
        detector.enabled = requiredBool(request, "enabled");
        detector.distance = requiredBool(request, "distance"); detector.nearestPoints = detector.distance;
        detector.visualization.showNearestPoints = detector.distance;
        auto existing = std::find_if(document.collision.detectors.begin(), document.collision.detectors.end(),
            [&](const simulation_project::CollisionDetectorDesc& d) { return d.id == id; });
        if(existing == document.collision.detectors.end()) document.collision.detectors.push_back(detector);
        else *existing = detector;
        document.collision.query.enabled = true;
        if(!viewport_->rebuildCollisionDetectorsFromDocument(document)) throw std::runtime_error("Detector rebuild failed; inspect runtime before retrying");
        return {{"detectors", detectorsJson(viewport_)}, {"detector_id", text(id)}};
    }
    if(op == "set_detector_options") {
        const auto id = request.value("detector_id").toString().toStdString();
        auto detector = std::find_if(document.collision.detectors.begin(), document.collision.detectors.end(),
            [&](const simulation_project::CollisionDetectorDesc& d) { return d.id == id; });
        if(detector == document.collision.detectors.end()) throw std::runtime_error("Unknown detector_id");
        if(request.contains("enabled")) detector->enabled = requiredBool(request, "enabled");
        if(request.contains("distance")) {
            detector->distance = requiredBool(request, "distance");
            detector->nearestPoints = detector->distance;
            detector->visualization.showNearestPoints = detector->distance;
            if(detector->distance) detector->visualization.visible = true;
        }
        if(!viewport_->rebuildCollisionDetectorsFromDocument(document)) throw std::runtime_error("Detector rebuild failed");
    } else if(op == "query_collision") {
        const auto id = request.value("detector_id").toString();
        if(!viewport_->collisionQueriesEnabled()) throw std::runtime_error("Global collision queries are disabled");
        if(!viewport_->refreshCollisionDetectorNearest(id)) throw std::runtime_error("Collision query failed; inspect detector state");
    } else if(op != "detectors") throw std::runtime_error("Unknown operation");
    auto baffles=QJsonDocument::fromJson(QByteArray::fromStdString(viewport_->virtualBaffleStatus())).object();
    auto detectors=detectorsJson(viewport_);
    for(int i=0;i<detectors.size();++i){auto d=detectors[i].toObject();d["selected_pairs_in_collision"]=d["in_collision"];d["virtual_baffle_collision"]=baffles.value("in_collision");
        if(baffles.value("in_collision").toBool()){d["in_collision"]=true;d["min_distance"]=QJsonValue();d["constraint_diagnostic"]=baffles.value("state_diagnostic");}
        if(!baffles.value("error").toString().isEmpty()){d["valid"]=false;d["error"]=baffles.value("error");}detectors[i]=d;}
    return {{"enabled", viewport_->collisionQueriesEnabled()}, {"detectors", detectors},{"virtual_baffles",baffles}};
}

