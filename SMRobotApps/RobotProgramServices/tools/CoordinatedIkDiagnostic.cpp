#include <NativePlanning/ProjectMotionPlanning/ProjectTrajectoryRecord.h>
#include <NativePlanning/ProjectMotionPlanning/ProgramDemoTrajectory.h>
#include <NativePlanning/ProjectMotionPlanning/CoordinatedInverseKinematics.h>
#include <NativePlanning/ProjectMotionPlanning/UserFrameBinding.h>
#include <SimulationProject/ProjectIo.h>
#include <QCoreApplication>
#include <QJsonDocument>
#include <fstream>
#include <iostream>

int main(int argc,char** argv) {
    QCoreApplication app(argc,argv);
    try {
        if(argc<3) throw std::runtime_error("Usage: CoordinatedIkDiagnostic project.json report.json [maxIterations] [externalMotionWeight]");
        const auto path=std::filesystem::u8path(argv[1]);
        simulation_project::ProjectDocument document;std::string error;
        if(!simulation_project::loadProjectDocument(path,document,&error)) throw std::runtime_error(error);
        QJsonObject record;
        for(const auto& ext:document.extensions) if(ext.key.rfind("rws.trajectory.",0)==0) {
            record=QJsonDocument::fromJson(QByteArray::fromStdString(ext.serializedPayload)).object();break;
        }
        if(record.isEmpty()) throw std::runtime_error("No trajectory record");
        const auto robot=record.value("robot_id").toString(QString::fromStdString(document.robots.front().id)).toStdString();
        auto model=rws_native_planning::ProjectCoordinatedKinematics::create(document,path.parent_path(),robot,"","",error);
        if(!model.forward) throw std::runtime_error(error);
        if(argc>6) {
            const std::string seedMode=argv[6];
            const double home[]={0,-.45,0,-1.6,0,1.35,.4};
            for(std::size_t j=0;j<model.armJointCount;++j)
                model.seed[j]=seedMode=="home" && j<7?home[j]:(model.bounds[j].lower+model.bounds[j].upper)*.5;
        }
        rws_native_planning::CoordinatedIkOptions options;
        options.useGpu=qEnvironmentVariable("RWS_PROGRAM_DEMO_IK","cpu")!="cpu";
        if(argc>3) options.maxIterations=std::stoi(argv[3]);
        if(argc>4) options.externalMotionWeight=std::stod(argv[4]);
        if(argc>5 && std::string(argv[5])=="position") options.orientationPolicy=rws_native_planning::CoordinatedOrientationPolicy::PositionPriority;
        if(record.value("frame")=="world") options.targetFrame=rws_native_planning::CoordinatedTargetFrame::World;
        else {
            const auto local=rws_native_planning::UserFrameBinding::read(document).local;
            const auto forward=model.forward;
            model.forward=[forward,local](const auto& q) {auto frames=forward(q);frames.worldWorkpiece=frames.worldWorkpiece*local;return frames;};
            if(model.deviceForward) {
                const auto device=model.deviceForward;
                model.deviceForward=[device,local](const auto& rows) {auto frames=device(rows);for(auto& f:frames)f.worldWorkpiece=f.worldWorkpiece*local;return frames;};
            }
        }
        rws_native_planning::StoredMotionPlan source;source.robotId=robot;source.id="diagnostic";
        const auto moves=rws_native_program::readProgramTrajectoryMoves(record,Eigen::Isometry3d::Identity());
        std::size_t corners=0;const auto samples=rws_native_program::ProgramDemoTrajectory::sample(moves,30,corners);
        for(const auto& sample:samples) source.cartesianControlPoints.points.push_back(sample.point);
        const auto result=rws_native_planning::CoordinatedTrajectoryInverseKinematics::solve(source,model,options);
        nlohmann::json report{{"success",result.success},{"message",result.message},{"failed_sample_1based",result.failedSourcePoint+1},
            {"sample_count",samples.size()},{"input_point_count",moves.size()},{"collision_checked",result.collisionChecked},
            {"orientation_adjusted",result.orientationAdjusted},{"max_position_error_mm",result.maxPositionError*1000},
              {"max_orientation_error_deg",result.maxOrientationError*180/std::acos(-1.0)},
              {"gpu_batches",result.gpuBatches},{"kinematics_backend",result.kinematicsBackend}};
        if(!result.success && result.failedSourcePoint<samples.size()) {
            const auto& failed=samples[result.failedSourcePoint];report["input_move_1based"]=failed.move+1;
            report["failed_pose"]=rws_native_planning::UserFrameBinding::jsonPose(failed.point.tcpPose);
        }
        std::ofstream output(std::filesystem::u8path(argv[2]));output<<report.dump(2);
        std::cout<<report.dump(2)<<std::endl;return 0;
    } catch(const std::exception& error) {std::cerr<<error.what()<<std::endl;return 1;}
}
