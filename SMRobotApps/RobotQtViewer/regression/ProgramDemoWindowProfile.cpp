#include <NativePlanning/ProjectMotionPlanning/ProjectTrajectoryRecord.h>
#include "PlaybackWindowProfile.h"
#include <RobotViewport.h>
#include <QAction>
#include <QDockWidget>
#include <QDir>
#include <QApplication>
#include <QComboBox>
#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QSlider>
#include <QSpinBox>
#include <QInputDialog>
#include <QEventLoop>
#include <QStatusBar>
#include "UserCoordinateFrame.h"
#include "PlanningDataSource.h"
#include <NativePlanning/ProjectMotionPlanning/ProgramDemoTrajectory.h>
#include <VisualizationSDK/CustomMesh.h>
#include <cmath>
#include <algorithm>
#include <vector>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <QThread>
#include <iostream>
#include <memory>

namespace {
void installSprayDirectionResponder(QWidget& window) {
    auto* responder=new QTimer(&window);responder->setInterval(20);
    QObject::connect(responder,&QTimer::timeout,&window,[&window]() {
        for(auto* dialog:window.findChildren<QInputDialog*>("nativeRobotRunSprayDirectionDialog")) {
            if(!dialog->isVisible() || dialog->property("profileAnswered").toBool())continue;
            dialog->setProperty("profileAnswered",true);
            dialog->setTextValue(window.property("profileSprayAxis").toString().isEmpty()?"-Z":window.property("profileSprayAxis").toString());
            window.setProperty("profileSprayDialogCount",window.property("profileSprayDialogCount").toInt()+1);
            dialog->accept();
        }
    });responder->start();
}
}

// Opt-in integration driver for the real Robot Run buttons and preparation job.
void startProgramDemoWindowProfile(QWidget& window,const QString& reportFile) {
    installSprayDirectionResponder(window);
    struct State {
        QElapsedTimer clock,playing;
        QWidget* panel=nullptr;
        int stage=0;
        bool collisionEnabledDuringPlayback=false, collisionDisabledDuringPlayback=false;
        std::vector<double> start;
        QJsonArray coordinatedSourcePoints;
        std::string coordinatedSourceKey;
        QJsonObject report;
    };
    const auto state=std::make_shared<State>();state->clock.start();
    auto* timer=new QTimer(&window);timer->setInterval(100);
    const auto finish=[state,timer,reportFile](bool ok,const QString& message) {
        timer->stop();state->report["success"]=ok;state->report["message"]=message;
        state->report["elapsed_s"]=state->clock.elapsed()/1000.0;
        QFile file(reportFile);
        if(file.open(QIODevice::WriteOnly))file.write(QJsonDocument(state->report).toJson(QJsonDocument::Indented));
        std::cout<<"PROGRAM_DEMO_PROFILE "<<QJsonDocument(state->report).toJson(QJsonDocument::Compact).constData()<<std::endl;
        qApp->exit(ok?0:1);
    };
    QObject::connect(timer,&QTimer::timeout,&window,[&window,state,finish,reportFile]() {
        if(state->clock.elapsed()>900000){finish(false,"Native program profile timed out");return;}
        auto* viewport=window.findChild<RobotViewport*>();
        if(!viewport){finish(false,"Viewport unavailable");return;}
        if(state->stage==0) {
            if(state->clock.elapsed()<1500)return;
            for(auto* action:window.findChildren<QAction*>()) {
                if(action->actionGroup() && action->objectName()==QStringLiteral("nativeProgramRunWorkbench")) {
                    action->trigger();break;
                }
            }
            auto* combo=window.findChild<QComboBox*>("nativeRobotRunProgramCombo");
            if(!combo){finish(false,"Robot Run program controls unavailable");return;}
            state->panel=combo->parentWidget();
            const auto mode=qEnvironmentVariable("RWS_PROFILE_INTERPOLATION");
            if(!mode.isEmpty()) {
                auto* selector=window.findChild<QComboBox*>("nativeRobotRunInterpolationMode");
                if(!selector || selector->findData(mode)<0){finish(false,"Interpolation selector unavailable");return;}
                selector->setCurrentIndex(selector->findData(mode));
            }
            int index=-1;
            const auto requested=qEnvironmentVariable("RWS_PROFILE_TRAJECTORY_ID");
            for(int i=0;i<combo->count();++i)if(requested.isEmpty()?combo->itemText(i).contains("ATWEO.LS"):combo->itemData(i).toString()==requested){index=i;break;}
            if(index<0){finish(false,"ATWEO.LS unavailable");return;}
            combo->setCurrentIndex(index);
            QCoreApplication::processEvents(QEventLoop::AllEvents,100);
            if(qEnvironmentVariableIntValue("RWS_PROFILE_COORDINATED_PREPARE")) {
                state->coordinatedSourceKey=combo->itemData(index).toString().toStdString();
                for(const auto& extension:viewport->runtimeDocumentSnapshot().extensions)
                    if(extension.key==state->coordinatedSourceKey) state->coordinatedSourcePoints=
                        QJsonDocument::fromJson(QByteArray::fromStdString(extension.serializedPayload)).object().value("points").toArray();
            }
            if(qEnvironmentVariableIntValue("RWS_PROFILE_PREVIEW_ONLY")) {
                const auto read=[&](){return QJsonDocument::fromJson(viewport->property("programTrajectoryPreviewReport").toByteArray()).object();};
                auto original=read();const auto originalPoints=viewport->trajectoryPreviewPoints();
                if(original.isEmpty() || originalPoints.empty()){finish(false,"Selected trajectory has no immediate preview");return;}
                int alternate=-1;
                for(int i=0;i<combo->count();++i)if(i!=index && combo->itemData(i).toString().startsWith("rws.trajectory.")){alternate=i;break;}
                if(alternate<0){finish(false,"Need two source paths for selection regression");return;}
                window.setProperty("profileSprayAxis","+Z");combo->setCurrentIndex(alternate);
                const auto other=read();const auto otherPoints=viewport->trajectoryPreviewPoints();
                if(other["library_id"]==original["library_id"] || other["axis"].toString()!="+z" || otherPoints.empty()) {
                    finish(false,"Trajectory switch or +Z direction did not reach viewport");return;
                }
                bool differs=originalPoints.size()!=otherPoints.size();
                for(std::size_t i=0;!differs && i<originalPoints.size();++i)
                    differs=std::abs(originalPoints[i].positionX-otherPoints[i].positionX)+std::abs(originalPoints[i].positionY-otherPoints[i].positionY)+std::abs(originalPoints[i].positionZ-otherPoints[i].positionZ)>1e-8;
                if(!differs){finish(false,"Two different trajectories still display identical path");return;}
                window.setProperty("profileSprayAxis","-Z");combo->setCurrentIndex(index);
                const auto restored=read();const auto restoredPoints=viewport->trajectoryPreviewPoints();
                if(restored["library_id"]!=original["library_id"] || restored["axis"].toString()!="-z" || restoredPoints.size()!=originalPoints.size()) {
                    finish(false,"Switching back retained the other path or spray direction");return;
                }
                if(restored["blended_corners"].toInt()<1 || restored["preview_points"].toInt()<=restored["source_points"].toInt()) {
                    finish(false,"CNT sampled curve was not displayed");return;
                }
                for(std::size_t i=0;i<restoredPoints.size();++i) {
                    const auto& a=originalPoints[i];const auto& b=restoredPoints[i];
                    if(std::abs(a.positionX-b.positionX)+std::abs(a.positionY-b.positionY)+std::abs(a.positionZ-b.positionZ)>1e-10) {
                        finish(false,"Roundtrip trajectory selection moved TCP coordinates");return;
                    }
                }
                state->report["original"]=original;state->report["other"]=other;state->report["restored"]=restored;
                state->report["direction_dialogs"]=window.property("profileSprayDialogCount").toInt();
                state->report["distinct_paths"]=differs;
                state->report["cnt_sample_preview"]=true;
                viewport->grabFramebuffer().save(QFileInfo(reportFile).absolutePath()+"/trajectory-preview.png");
                finish(true,"Native trajectory selection, CNT preview and +/-Z first-hit projection passed");return;
            }
            if(window.findChild<QPushButton*>("nativeRobotRunProgramStart")->isEnabled()) {
                finish(false,"Start must require explicit preparation");return;
            }
            state->report["start_requires_preparation"]=true;
            window.findChild<QPushButton*>("nativeRobotRunProgramPrepare")->click();
            state->playing.start();state->stage=10;return;
        }
        auto* status=window.findChild<QLabel*>("nativeRobotRunProgramStatus");
        auto* start=window.findChild<QPushButton*>("nativeRobotRunProgramStart");
        if(state->stage>=2 && state->stage<=7) {
            double maximumError=0;
            for(int j=1;j<=6;++j) {
                const auto name=QString("J%1").arg(j);
                const auto* spin=state->panel->findChild<QDoubleSpinBox*>("nativeRobotRunJointValue_"+name);
                const auto* slider=state->panel->findChild<QSlider*>("nativeRobotRunJointSlider_"+name);
                const double degrees=viewport->robotJointValue("m710ic_50_controller",name)*180.0/3.14159265358979323846;
                if(!spin || !slider || !spin->isEnabled() || !slider->isEnabled() ||
                   std::abs(spin->value()-degrees)>.00051 || std::abs(slider->value()/10.0-degrees)>.101) {
                    finish(false,"Joint angle controls differ from displayed robot: "+name);return;
                }
                maximumError=std::max(maximumError,std::abs(spin->value()-degrees));
                if(std::abs(degrees)>180.01)state->report["unwrapped_joint_display_verified"]=true;
            }
            state->report["joint_controls_sync_checks"]=state->report["joint_controls_sync_checks"].toInt()+1;
            state->report["max_joint_display_error_deg"]=std::max(maximumError,state->report["max_joint_display_error_deg"].toDouble());
        }
        if(state->stage==10 && state->playing.elapsed()>200) {
            window.findChild<QPushButton*>("nativeRobotRunProgramStop")->click();
            state->playing.restart();state->stage=11;return;
        }
        if(state->stage==11 && state->playing.elapsed()>300) {
            if(!state->panel->property("programDemoReport").toByteArray().isEmpty()) {
                finish(false,"Cancelled preparation published a stale result");return;
            }
            state->report["preparation_cancel"]=true;
            window.findChild<QPushButton*>("nativeRobotRunProgramPrepare")->click();
            state->stage=1;return;
        }
        if(state->stage==1) {
            if(qEnvironmentVariableIntValue("RWS_PROFILE_COORDINATED_PREPARE")) {
                const auto encoded=state->panel->property("coordinatedMotionReport").toByteArray();
                if(encoded.isEmpty()) {
                    if(window.findChild<QPushButton*>("nativeRobotRunProgramPrepare")->isEnabled() && status)
                        finish(false,status->text());
                    return;
                }
                state->report["preparation"]=QJsonDocument::fromJson(encoded).object();
                state->report["status"]=status?status->text():QString();
                bool preserved=false;
                for(const auto& extension:viewport->runtimeDocumentSnapshot().extensions)
                    if(extension.key==state->coordinatedSourceKey) preserved=state->coordinatedSourcePoints==
                        QJsonDocument::fromJson(QByteArray::fromStdString(extension.serializedPayload)).object().value("points").toArray();
                state->report["source_pose_preserved"]=preserved;
                if(!preserved) {finish(false,"Preparation modified imported source poses");return;}
                state->panel->grab().save(reportFile+".controls.png");
                viewport->grabFramebuffer().save(reportFile+".png");
                  if(qEnvironmentVariableIntValue("RWS_PROFILE_COORDINATED_RATE_TEST")) {
                      if(!start->isEnabled()){finish(false,"Start unavailable after preparation");return;}
                      auto* rate=state->panel->findChild<QDoubleSpinBox*>("nativeRobotRunPlaybackRate");
                      if(!rate){finish(false,"Playback rate control missing");return;}
                      rate->setValue(50);start->click();state->playing.restart();state->stage=20;return;
                  }
                finish(start->isEnabled(),"Coordinated preparation through actual Robot Run controls completed");return;
            }
            const auto encoded=state->panel->property("programDemoReport").toByteArray();
            if(encoded.isEmpty()) {
                if(window.findChild<QPushButton*>("nativeRobotRunProgramPrepare")->isEnabled() && status) {
                    finish(false,status->text());return;
                }
                if(start->isEnabled() && status && !status->text().contains(QStringLiteral("\u53ef\u505c\u6b62")))
                    finish(false,status->text());
                return;
            }
            state->report["preparation"]=QJsonDocument::fromJson(encoded).object();
            state->report["preparation_s"]=state->clock.elapsed()/1000.0;
            if(qEnvironmentVariableIntValue("RWS_PROFILE_PREPARE_ONLY")) {
                const auto mode=qEnvironmentVariable("RWS_PROFILE_INTERPOLATION");
                if(!mode.isEmpty()) {
                    const auto report=state->report["preparation"].toObject();
                    if(report["interpolation"].toString()!=mode ||
                        (mode=="linear" && (report["cnt_model"].toString()!="none" || report["blended_corners"].toInt()!=0)) ||
                        (mode=="cnt" && report["cnt_model"].toString()!="geometric_four_point")) {
                        finish(false,"Prepared program did not use selected interpolation");return;
                    }
                    auto* selector=window.findChild<QComboBox*>("nativeRobotRunInterpolationMode");
                    auto* trace=window.findChild<QCheckBox*>("nativeRobotRunTcpTrace");
                    const bool checked=trace->isChecked();
                    state->panel->grab().save(reportFile+".controls.png");
                    selector->setCurrentIndex(selector->findData(mode=="linear"?"CNTv1":"linear"));
                    if(start->isEnabled() || !state->panel->property("programDemoReport").toByteArray().isEmpty() || trace->isChecked()!=checked) {
                        finish(false,"Mode switch failed to invalidate ready playback independently of TCP visibility");return;
                    }
                    state->report["mode_change_invalidates_prepared_playback"]=true;
                    state->report["tcp_visibility_independent"]=true;
                }
                finish(true,"Native program preparation and independent actual-model FK checks passed");return;
            }
            for(int j=1;j<=6;++j)state->start.push_back(viewport->robotJointValue("m710ic_50_controller",QString("J%1").arg(j)));
            start->click();
            const auto initial=state->report["preparation"].toObject()["initial_joints"].toArray();
            if(initial.size()!=6){finish(false,"Initial joint evidence missing");return;}
            for(int j=1;j<=6;++j)if(std::abs(viewport->robotJointValue("m710ic_50_controller",QString("J%1").arg(j))-initial[j-1].toDouble())>1e-9) {
                finish(false,"Start did not immediately reset to prepared origin");return;
            }
            state->report["start_resets_to_prepared_origin"]=true;
            state->playing.start();state->stage=2;return;
        }
          if(state->stage==20 && state->playing.elapsed()>500) {
              const double advanced=state->panel->property("trajectoryPlaybackTime").toDouble();
              state->report["playback_50x_time_s"]=advanced;
              state->report["playback_wall_time_s"]=state->playing.elapsed()/1000.0;
              if(advanced<15 || advanced>50){finish(false,"50x playback did not advance expected simulation time");return;}
              state->panel->grab().save(reportFile+".playing-controls.png");
              viewport->grabFramebuffer().save(reportFile+".playing.png");
              window.findChild<QPushButton*>("nativeRobotRunProgramPause")->click();
              state->panel->findChild<QDoubleSpinBox*>("nativeRobotRunPlaybackRate")->setValue(.5);
              state->playing.restart();state->stage=21;return;
          }
          if(state->stage==21 && state->playing.elapsed()>200) {
              if(state->panel->property("trajectoryPlaybackTime").toDouble()!=state->report["playback_50x_time_s"].toDouble()) {
                  finish(false,"Changing rate while paused advanced playback");return;
              }
              state->report["paused_rate_change_preserves_time"]=true;
              window.findChild<QPushButton*>("nativeRobotRunProgramStop")->click();
              finish(true,"Coordinated preparation, 50x playback and paused rate change passed in actual window");return;
          }
          if(state->stage==2 && state->playing.elapsed()>500 && !state->collisionEnabledDuringPlayback) {
            auto* button=window.findChild<QPushButton*>("nativeRobotRunCollisionMonitoringButton");
            if(!button || !button->isEnabled()) { finish(false,"Collision switch unavailable during playback"); return; }
            if(button->isChecked()) button->click();
            button->click();
            if(!button->isChecked() || !viewport->collisionQueriesEnabled() ||
                !window.findChild<QPushButton*>("nativeRobotRunProgramPause")->isEnabled() ||
                state->panel->property("programDemoReport").toByteArray().isEmpty()) {
                finish(false,"Enabling collision detection interrupted playback");return;
            }
            auto* baffles=window.findChild<QCheckBox*>("nativeRobotRunVirtualBafflesVisible");
            if(!baffles || !baffles->isEnabled()) {finish(false,"Baffle visibility unavailable during playback");return;}
            const auto prepared=state->panel->property("programDemoReport").toByteArray();
            baffles->setChecked(true);
            viewport->grabFramebuffer().save(reportFile+".baffle-visible.png");
            baffles->click();
            viewport->grabFramebuffer().save(reportFile+".baffle-hidden.png");
            if(viewport->virtualBafflesVisible() || !viewport->collisionQueriesEnabled() ||
                state->panel->property("programDemoReport").toByteArray()!=prepared ||
                !window.findChild<QPushButton*>("nativeRobotRunProgramPause")->isEnabled()) {
                finish(false,"Hiding baffles changed detection or playback");return;
            }
            state->report["baffle_visibility_during_playback"]=true;
            state->collisionEnabledDuringPlayback=true;
        }
        if(state->stage==2 && state->playing.elapsed()>1300 && !state->collisionDisabledDuringPlayback) {
            auto* button=window.findChild<QPushButton*>("nativeRobotRunCollisionMonitoringButton");
            button->click();
            if(button->isChecked() || viewport->collisionQueriesEnabled() ||
                !window.findChild<QPushButton*>("nativeRobotRunProgramPause")->isEnabled() ||
                state->panel->property("programDemoReport").toByteArray().isEmpty()) {
                finish(false,"Disabling collision detection interrupted playback");return;
            }
            state->collisionDisabledDuringPlayback=true;
            state->report["collision_toggle_during_playback"]=true;
            button->click();
            if(viewport->virtualBafflesVisible()) {finish(false,"Runtime rebuild restored hidden baffles");return;}
            button->click();
            window.findChild<QCheckBox*>("nativeRobotRunVirtualBafflesVisible")->setChecked(true);
        }
        if(state->stage==2 && state->playing.elapsed()>2500) {
            double change=0;
            for(int j=1;j<=6;++j)change+=std::abs(viewport->robotJointValue("m710ic_50_controller",QString("J%1").arg(j))-state->start[j-1]);
            if(change<1e-5){finish(false,"Playback did not move displayed joints");return;}
            state->report["displayed_joint_change_rad"]=change;
            const auto image=viewport->grabFramebuffer();image.save(reportFile+".png");
            state->panel->grab().save(reportFile+".controls.png");
            window.findChild<QPushButton*>("nativeRobotRunProgramPause")->click();
            state->start.clear();
            for(int j=1;j<=6;++j)state->start.push_back(viewport->robotJointValue("m710ic_50_controller",QString("J%1").arg(j)));
            state->playing.restart();state->stage=3;return;
        }
        if(state->stage==3 && state->playing.elapsed()>300) {
            for(int j=1;j<=6;++j)if(std::abs(viewport->robotJointValue("m710ic_50_controller",QString("J%1").arg(j))-state->start[j-1])>1e-9) {
                finish(false,"Pause changed displayed joints");return;
            }
            window.findChild<QPushButton*>("nativeRobotRunProgramPause")->click();
            state->playing.restart();state->stage=4;return;
        }
        if(state->stage==4 && state->playing.elapsed()>300) {
            double change=0;
            for(int j=1;j<=6;++j)change+=std::abs(viewport->robotJointValue("m710ic_50_controller",QString("J%1").arg(j))-state->start[j-1]);
            if(change<1e-7){finish(false,"Resume did not move displayed joints");return;}
            state->report["pause_resume"]=true;state->stage=5;return;
        }
        if(state->stage==5 && !window.findChild<QPushButton*>("nativeRobotRunProgramPause")->isEnabled()) {
            const auto final=state->report["preparation"].toObject()["final_joints"].toArray();
            if(final.size()!=6){finish(false,"Final joint evidence missing");return;}
            for(int j=1;j<=6;++j)if(std::abs(viewport->robotJointValue("m710ic_50_controller",QString("J%1").arg(j))-final[j-1].toDouble())>1e-6) {
                finish(false,"Completed playback differs from final selected joints");return;
            }
            state->report["full_playback_completed"]=true;
            viewport->grabFramebuffer().save(reportFile+".final.png");
            start->click();state->playing.restart();state->stage=6;return;
        }
        if(state->stage==6 && state->playing.elapsed()>300) {
            window.findChild<QPushButton*>("nativeRobotRunProgramStop")->click();
            state->start.clear();
            for(int j=1;j<=6;++j)state->start.push_back(viewport->robotJointValue("m710ic_50_controller",QString("J%1").arg(j)));
            state->playing.restart();state->stage=7;return;
        }
        if(state->stage==7 && state->playing.elapsed()>300) {
            for(int j=1;j<=6;++j)if(std::abs(viewport->robotJointValue("m710ic_50_controller",QString("J%1").arg(j))-state->start[j-1])>1e-9) {
                finish(false,"Stop changed displayed joints");return;
            }
            state->report["stop_holds_pose"]=true;
            const auto prepared=state->panel->property("programDemoReport").toByteArray();
            if(prepared.isEmpty() || !start->isEnabled()) {finish(false,"Stop discarded prepared trajectory");return;}
            start->click();
            const auto initial=state->report["preparation"].toObject()["initial_joints"].toArray();
            for(int j=1;j<=6;++j)if(std::abs(viewport->robotJointValue("m710ic_50_controller",QString("J%1").arg(j))-initial[j-1].toDouble())>1e-9) {
                finish(false,"Restart after Stop did not reset to prepared origin");return;
            }
            if(state->panel->property("programDemoReport").toByteArray()!=prepared ||
                !window.findChild<QPushButton*>("nativeRobotRunProgramPause")->isEnabled()) {
                finish(false,"Restart after Stop invoked preparation");return;
            }
            state->report["restart_after_stop_reuses_preparation"]=true;
            state->playing.restart();state->stage=8;return;
        }
        if(state->stage==8 && state->playing.elapsed()>300) {
            const auto initial=state->report["preparation"].toObject()["initial_joints"].toArray();
            double change=0;
            for(int j=1;j<=6;++j)change+=std::abs(viewport->robotJointValue("m710ic_50_controller",QString("J%1").arg(j))-initial[j-1].toDouble());
            if(change<1e-7){finish(false,"Restart after Stop did not move");return;}
            window.findChild<QPushButton*>("nativeRobotRunProgramStop")->click();
            finish(true,"Explicit preparation, origin reset, cached restart and native LS/CNT playback verified");
        }
    });
    timer->start();
}

// Exercise actual module actions, viewport geometry cleanup and absolute placement.
void startWorkbenchHandoffWindowProfile(QWidget& window,const QString& reportFile) {
    installSprayDirectionResponder(window);
    QTimer::singleShot(1700,&window,[&window,reportFile]() {
        QJsonObject report;
        const auto finish=[&report,reportFile](bool ok,const QString& message) {
            report["success"]=ok;report["message"]=message;
            QFile file(reportFile);
            if(file.open(QIODevice::WriteOnly))file.write(QJsonDocument(report).toJson(QJsonDocument::Indented));
            std::cout<<"WORKBENCH_HANDOFF_PROFILE "<<QJsonDocument(report).toJson(QJsonDocument::Compact).constData()<<std::endl;
            qApp->exit(ok?0:1);
        };
        auto* viewport=window.findChild<RobotViewport*>();
        auto* planning=window.findChild<QAction*>("freeformTrajPlanWorkbench");
        QAction* run=window.findChild<QAction*>("nativeProgramRunWorkbench");
        if(!viewport || !planning || !run) {finish(false,"Workbench actions unavailable");return;}
        const auto original=viewport->runtimeDocumentSnapshot();
        const auto user=robot_qt_viewer::userCoordinateFrame(original);
        std::vector<std::string> workpieces;
        for(const auto& object:original.objects) if(robot_qt_viewer::belongsToUserFrame(original,object)) workpieces.push_back(object.id);
        if(workpieces.empty()){finish(false,"No workpieces to verify");return;}
        const auto placementMatches=[&](const simulation_project::TransformDesc& expected) {
            const auto snapshot=viewport->runtimeDocumentSnapshot();
            for(const auto& id:workpieces) {
                const auto found=std::find_if(snapshot.objects.begin(),snapshot.objects.end(),[&](const auto& object){return object.id==id;});
                if(found==snapshot.objects.end() || !robot_qt_viewer::coordinateTransform(found->transform).matrix().isApprox(
                    robot_qt_viewer::coordinateTransform(expected).matrix(),1e-10)) return false;
            }
            return robot_qt_viewer::coordinateTransform(robot_qt_viewer::userCoordinateFrame(snapshot)).matrix().isApprox(
                robot_qt_viewer::coordinateTransform(user).matrix(),1e-10);
        };
        const auto activeRecord=[&]() {
            const auto document=viewport->runtimeDocumentSnapshot();
            QString id;
            for(const auto& extension:document.extensions) if(extension.key=="rws.active_trajectory")
                id=QJsonDocument::fromJson(QByteArray::fromStdString(extension.serializedPayload)).object().value("id").toString();
            for(const auto& extension:document.extensions) if(extension.key=="rws.trajectory."+id.toStdString())
                return QJsonDocument::fromJson(QByteArray::fromStdString(extension.serializedPayload)).object();
            return QJsonObject{};
        };
        const auto previewMatches=[&](const simulation_project::TransformDesc& placement) {
            const auto record=activeRecord();
            const auto points=record.value("points").toArray();
            const auto preview=viewport->trajectoryPreviewPoints();
            if(points.isEmpty() || preview.size()!=std::size_t(points.size())) {
                report["source_point_count"]=points.size();report["visible_preview_point_count"]=int(preview.size());return false;
            }
            const auto world=robot_qt_viewer::coordinateTransform(placement);
            const auto moves=rws_native_program::readProgramTrajectoryMoves(record,world);
            for(int i=0;i<points.size();++i) {
                const auto xyz=points[i].toObject().value("position_m").toArray();
                const auto q=points[i].toObject().value("quaternion_xyzw").toArray();
                const Eigen::Vector3d expected=world*Eigen::Vector3d(xyz[0].toDouble(),xyz[1].toDouble(),xyz[2].toDouble());
                const auto rotation=(world.linear()*Eigen::Quaterniond(q[3].toDouble(),q[0].toDouble(),q[1].toDouble(),q[2].toDouble()).toRotationMatrix()).eval();
                const auto& p=preview[i];
                Eigen::Matrix3d axes;
                axes<<p.frameXAxisX,p.frameYAxisX,p.frameZAxisX,p.frameXAxisY,p.frameYAxisY,p.frameZAxisY,p.frameXAxisZ,p.frameYAxisZ,p.frameZAxisZ;
                if((Eigen::Vector3d(p.positionX,p.positionY,p.positionZ)-expected).norm()>1e-9 ||
                    !axes.isApprox(rotation,1e-9) || !moves[i].pose.translation().isApprox(expected,1e-9) ||
                    !moves[i].pose.linear().isApprox(rotation,1e-9)) return false;
            }
            report["trajectory_pose_checks"]=report["trajectory_pose_checks"].toInt()+points.size();
            return true;
        };
        const auto originalRecord=activeRecord();
        QString previewError;
        if(!viewport->renderTrajectoryRecord(originalRecord,previewError)) { finish(false,previewError);return; }
        if(!previewMatches(user)){finish(false,"Initial trajectory preview differs from workpiece frame");return;}
        planning->trigger();
        if(!planning->isChecked() || !placementMatches({})) {
            report["planning_checked"]=planning->isChecked();report["planning_enabled"]=planning->isEnabled();
            if(auto* status=window.findChild<QStatusBar*>())report["status"]=status->currentMessage();
            QJsonArray poses;
            for(const auto& object:viewport->runtimeDocumentSnapshot().objects) poses.append(QJsonObject{
                {"id",QString::fromStdString(object.id)},{"x",object.transform.x},{"y",object.transform.y},{"z",object.transform.z}});
            report["runtime_poses"]=poses;
            finish(false,"Planning entry did not place workpiece at WORLD origin");return;
        }
        for(const auto& item:std::vector<std::pair<const char*,double>>{
                {"freeformLargeEndOffset",0},{"freeformSmallEndOffset",0},{"freeformSprayDistance",1}}) {
            auto* spin=window.findChild<QDoubleSpinBox*>(item.first);
            if(!spin || spin->value()!=item.second){finish(false,"Planning distance default mismatch");return;}
        }
        for(const auto& item:std::vector<std::pair<const char*,int>>{{"freeformTrajectoryCount",0},{"freeformSliceCount",0}}) {
            auto* spin=window.findChild<QSpinBox*>(item.first);
            if(!spin || spin->value()!=item.second){finish(false,"Planning count default mismatch");return;}
        }
        report["defaults_verified"]=true;
        if(!viewport->trajectoryPreviewPoints().empty()){finish(false,"Robot Run preview remained visible in planning");return;}
        run->trigger();
        if(!previewMatches(user)){finish(false,"Loaded USER trajectory did not return to USER frame");return;}
        planning->trigger();
        if(activeRecord()!=originalRecord || !viewport->trajectoryPreviewPoints().empty()) {
            finish(false,"Planning entry modified source poses or displayed a Robot Run preview");return;
        }
        // Publish through the actual shared data channel, then hand off a generated local path.
        auto* source=window.findChild<robot_qt_viewer::PlanningDataSource*>();
        if(!source){finish(false,"Freeform trajectory channel unavailable");return;}
        robot_qt_viewer::PlanningDataSnapshot generated;
        generated.modelObjectId=QString::fromStdString(workpieces.front());generated.modelPath="fixture.stl";generated.modelName="Handoff fixture";
        spraytrajectory::SpraySegment segment;
        for(int i=0;i<4;++i) {
            spraytrajectory::SprayPathPoint point;
            point.tcpPose.translation()=Eigen::Vector3d(.03*i,.02,.05);
            point.tcpPose.linear()=Eigen::AngleAxisd(.2*i,Eigen::Vector3d::UnitY()).toRotationMatrix();
            point.velocity=.1;point.time=.3*i;point.sprayEnabled=i!=2;
            segment.points.push_back(point);
        }
        generated.trajectory.segments.push_back(segment);source->publish(generated);

        QJsonArray handedOffSource;
        for(int pass=0;pass<3;++pass) {
            planning->trigger();
            if(!placementMatches({})){finish(false,"Repeated planning entry accumulated workpiece transform");return;}
            std::vector<smrobot::visualization::CustomMeshHandle> handles;
            for(const auto* owner:{"slices","referenceLines","slicePlanes","sliceSurfaces","trajectoryFrames","connections","frameConfiguration","uvTrajectory"}) {
                smrobot::visualization::CustomMeshDesc mesh;
                mesh.ownerId=std::string("freeformTrajPlan.")+owner;mesh.meshId="handoff-test";
                mesh.mesh.positions={{0,0,0},{0.1f,0,0},{0,0.1f,0}};mesh.mesh.indices={0,1,2};
                smrobot::visualization::CustomMeshHandle handle;
                if(!viewport->upsertCustomMesh(mesh,handle).success){finish(false,"Cannot create planning overlay fixture");return;}
                handles.push_back(handle);
            }
            run->trigger();
            if(!run->isChecked() || !placementMatches(user)){finish(false,"Robot Run did not place workpiece at USER frame");return;}
            const auto* combo=window.findChild<QComboBox*>("nativeRobotRunProgramCombo");
            const auto id = "rws.trajectory.freeform-" + generated.modelObjectId;
            if(!combo || combo->currentData().toString()!=id || activeRecord().value("producer").toString()!="freeform" ||
                !previewMatches(user)) {
                finish(false,"Robot Run did not select and display the handed-off path in USER");return;
            }
            for(const auto handle:handles) if(viewport->setCustomMeshVisible(handle,true).error!=smrobot::visualization::CustomMeshError::NotFound) {
                finish(false,"Planning overlay survived module handoff");return;
            }
            planning->trigger();
            if(!placementMatches({}) || !viewport->trajectoryPreviewPoints().empty()) {
                finish(false,"Returning to planning did not restore clean WORLD placement");return;
            }
            const auto record=activeRecord();
            const auto first=record.value("points").toArray().first().toObject().value("position_m").toArray();
            const auto sourcePoints=record.value("points").toArray();
            report["handoff_first_local_position_m"]=first;
            const bool positionMatches=first.size()==3 && std::abs(first[0].toDouble())<1e-10 &&
                std::abs(first[1].toDouble()-.02)<1e-10 && std::abs(first[2].toDouble()-.05)<1e-10;
            if(!positionMatches || (pass>0 && sourcePoints!=handedOffSource)) {
                finish(false,"Repeated handoff modified local source points");return;
            }
            handedOffSource=sourcePoints;
            report["repeated_source_points_identical"]=true;
        }
        run->trigger();
        if(!viewport->showStoredTrajectory("freeform-" + generated.modelObjectId,previewError) || !previewMatches(user)) {
            finish(false,"Cannot set up a visible retained path for the replaced workpiece test");return;
        }
        auto replaced=viewport->runtimeDocumentSnapshot();
        for(auto& extension:replaced.extensions) if(extension.key=="rws.trajectory."+activeRecord().value("library_id").toString().toStdString()) {
            auto record=QJsonDocument::fromJson(QByteArray::fromStdString(extension.serializedPayload)).object();
            record["workpiece_id"]="deleted-workpiece";
            extension.serializedPayload=QJsonDocument(record).toJson(QJsonDocument::Compact).toStdString();
        }
        if(!viewport->applyUserCoordinateFrameDocument(replaced) || !viewport->trajectoryPreviewPoints().empty()) {
            finish(false,"A retained path for a replaced model blocked scene updates");return;
        }
        report["deleted_workpiece_preview_cleared"]=true;
        report["round_trips"]=3;report["overlay_owners_cleared"]=8;
        report["planning_entry_clears_robot_run_preview"]=true;
        report["selected_trajectories_follow_workpiece"]=true;
        report["render_and_motion_targets_match"]=true;
        report["user_frame_unchanged"]=true;report["workpieces_checked"]=int(workpieces.size());
        finish(true,"Planning defaults, overlay removal and WORLD/USER placement verified");
    });
}

// Opt-in integration check of the actual shell, factories, dock ownership and GUI.
void startFeatureCoexistenceWindowProfile(QWidget& window, const QString& reportFile)
{
    struct Step { const char* action; const char* control; };
    const auto steps=std::make_shared<std::vector<Step>>(std::initializer_list<Step>{
        {"nativeProgramRunWorkbench","nativeRobotRunProgramCombo"},
        {"robotRunWorkbench",""},
        {"collisionOptimizationWorkbench","collisionOptimizationPanel"},
        {"collisionConfigWorkbench",""},
        {"motionPlanningWorkbench",""},
        {"freeformTrajPlanWorkbench",""},
        {"coatingAnalysisWorkbench","coatingProjectTrajectory"},
        {"passSpeedOptimizationWorkbench","coatingProjectTrajectory"},
        {"trajectoryOptimizationWorkbench",""},
        {"digitalTwinWorkbench",""},
        {"sprayProcessWorkbench",""},
        {"toolSetupWorkbench",""},
        {"calibrationTranslationWorkbench",""},
        {"projectAssemblyWorkbench",""},
        {"nativeProgramRunWorkbench","nativeRobotRunProgramCombo"},
        {"robotRunWorkbench",""},
        {"projectAssemblyWorkbench",""}});
    struct State { int step=0; bool waiting=false; QElapsedTimer clock; QJsonArray checks; };
    auto state=std::make_shared<State>();state->clock.start();
    auto* timer=new QTimer(&window);timer->setInterval(250);
    const auto finish=[timer,state,reportFile](bool passed,const QString& message) {
        timer->stop();QJsonObject report{{"success",passed},{"message",message},{"checks",state->checks}};
        QFile file(reportFile);if(file.open(QIODevice::WriteOnly))file.write(QJsonDocument(report).toJson(QJsonDocument::Indented));
        std::cout<<"FEATURE_COEXISTENCE_PROFILE "<<QJsonDocument(report).toJson(QJsonDocument::Compact).constData()<<std::endl;
        qApp->exit(passed?0:1);
    };
    QObject::connect(timer,&QTimer::timeout,&window,[&window,steps,state,finish,reportFile,timer]() {
        if(state->clock.elapsed()<1500 && !state->waiting)return;
        if(state->step==int(steps->size())){finish(true,"Original and imported workbenches, docks and communication GUI coexist");return;}
        const auto step=steps->at(std::size_t(state->step));
        auto* action=window.findChild<QAction*>(QString::fromLatin1(step.action));
        if(!action){finish(false,QString("Missing workbench action: ")+step.action);return;}
        if(!state->waiting) {
            action->trigger();state->clock.restart();state->waiting=true;return;
        }
        if(state->clock.elapsed()<350)return;
        if(!action->isChecked()){finish(false,QString("Workbench did not activate: ")+step.action);return;}
        if(*step.control) {
            auto* control=window.findChild<QWidget*>(QString::fromLatin1(step.control));
            if(!control || !control->isVisibleTo(&window)){finish(false,QString("Workbench GUI unavailable: ")+step.control);return;}
        }
        auto* nativeDock=window.findChild<QDockWidget*>("nativeProgramRunDetailsDock");
        const bool native=QString::fromLatin1(step.action)=="nativeProgramRunWorkbench";
        if(!native && nativeDock && nativeDock->isVisible()){finish(false,"Native details leaked into another workbench");return;}
        const bool coating=QString::fromLatin1(step.action)=="coatingAnalysisWorkbench" ||
            QString::fromLatin1(step.action)=="passSpeedOptimizationWorkbench";
        auto* coatingDock=window.findChild<QDockWidget*>("coatingAnalysisDetailsDock");
        if(coating && (!coatingDock || !coatingDock->isVisible())){finish(false,"Coating/pass speed tree is missing");return;}
        if(!coating && coatingDock && coatingDock->isVisible()){finish(false,"Coating tree leaked into another workbench");return;}
        const auto directory=QFileInfo(reportFile).absolutePath();
        window.grab().save(QDir(directory).filePath(QString("gui-%1-%2.png").arg(state->step,2,10,QChar('0')).arg(step.action)));
        if(state->step==0) {
            auto* details=window.findChild<QPushButton*>("nativeRobotRunCollisionDetailsButton");
            if(!details || !details->isEnabled()){finish(false,"Native result details unavailable");return;}
            details->click();
            if(!nativeDock || !nativeDock->isVisible()){finish(false,"Native details failed to open");return;}
            auto* communication=nativeDock->findChild<QPushButton*>("RoboguideCommunicationButton");
            if(!communication){finish(false,"ROBOGUIDE communication action missing");return;}
            communication->click();
            auto* dialog=window.findChild<QDialog*>("RoboguideCommunicationDialog");
            if(!dialog || !dialog->isVisible()){finish(false,"ROBOGUIDE communication GUI did not open");return;}
            dialog->grab().save(QDir(directory).filePath("gui-roboguide-communication.png"));
            if(qEnvironmentVariableIntValue("RWS_PROFILE_COMMUNICATION_LIVE")) {
                timer->stop();
                QTimer choose;choose.setInterval(50);
                QObject::connect(&choose,&QTimer::timeout,dialog,[dialog]() {
                    for(auto* selector:dialog->findChildren<QDialog*>("RoboguideStationSelector"))
                        if(selector->isVisible())selector->accept();
                });choose.start();
                const auto waitFor=[](const std::function<bool()>& condition,int maximumMs) {
                    QElapsedTimer clock;clock.start();
                    while(!condition() && clock.elapsed()<maximumMs) {
                        QCoreApplication::processEvents(QEventLoop::AllEvents,30);QThread::msleep(5);
                    }
                    return condition();
                };
                auto* connect=dialog->findChild<QPushButton*>("RoboguideConnectStation");
                auto* selected=dialog->findChild<QLabel*>("RoboguideSelectedStation");
                auto* read=dialog->findChild<QPushButton*>("RoboguideReadData");
                auto* csv=dialog->findChild<QPushButton*>("RoboguideExportCsv");
                auto* pdf=dialog->findChild<QPushButton*>("RoboguideExportPdf");
                if(!connect || !selected || !read || !csv || !pdf){finish(false,"Communication controls missing");return;}
                connect->click();
                if(!waitFor([selected](){return selected->text().contains("PID");},10000)) {
                    finish(false,"GUI could not discover/select the active station");return;
                }
                read->click();
                QElapsedTimer sampleClock;sampleClock.start();
                waitFor([&sampleClock](){return sampleClock.elapsed()>5000;},5500);
                read->click();
                if(!waitFor([csv,pdf](){return csv->isEnabled() && pdf->isEnabled();},15000)) {
                    finish(false,"GUI capture did not complete with exportable data");return;
                }
                const QDir capture(dialog->property("roboguideCaptureDirectory").toString());
                QDir().mkpath(QDir(directory).filePath("gui-live-capture"));
                for(const auto* name:{"frames.jsonl","session.json"}) {
                    const auto target=QDir(directory).filePath(QString("gui-live-capture/")+name);
                    if(!QFile::copy(capture.filePath(name),target)){finish(false,"Cannot retain GUI capture evidence");return;}
                }
                dialog->grab().save(QDir(directory).filePath("gui-roboguide-live-capture.png"));
                state->checks.append(QJsonObject{{"live_capture_gui",true},{"csv_enabled",true},{"pdf_enabled",true}});
                choose.stop();timer->start();
            }
            dialog->reject();
        }
        state->checks.append(QJsonObject{{"action",step.action},{"checked",true},{"coating_tree",coating},{"native_details",nativeDock && nativeDock->isVisible()}});
        ++state->step;state->waiting=false;state->clock.restart();
    });timer->start();
}
