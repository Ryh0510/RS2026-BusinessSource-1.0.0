#include "PlaybackWindowProfile.h"
#include "MainWindow.h"
#include <RobotViewport.h>
#include <QAction>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QLabel>
#include <QElapsedTimer>
#include <QFile>
#include <QInputDialog>
#include <QJsonDocument>
#include <QPushButton>
#include <QTimer>
#include <iostream>
#include <memory>

// Opt-in isolated regression: use the real context-menu command, preparation,
// timers and viewport; never starts against an existing GUI process.
void startTrajectoryVisibilityWindowProfile(QWidget& widget,const QString& reportFile)
{
    auto* window=dynamic_cast<MainWindow*>(&widget);
    struct State {
        QElapsedTimer clock,step;
        int stage=0;
        QWidget* panel=nullptr;
        QString id,library;
        QByteArray prepared;
        double time=0,revision=0,count=0;
        QJsonObject report;
    };
    auto state=std::make_shared<State>();state->clock.start();
    auto* responder=new QTimer(&widget);responder->setInterval(20);
    QObject::connect(responder,&QTimer::timeout,&widget,[window](){
        if(window)for(auto* dialog:window->findChildren<QInputDialog*>("nativeRobotRunSprayDirectionDialog")) if(dialog->isVisible()) {dialog->setTextValue("-Z");dialog->accept();}
    });responder->start();
    auto* timer=new QTimer(&widget);timer->setInterval(50);
    auto finish=[state,timer,reportFile](bool passed,const QString& message){
        timer->stop();state->report["success"]=passed;state->report["message"]=message;
        QFile file(reportFile);if(file.open(QIODevice::WriteOnly))file.write(QJsonDocument(state->report).toJson());
        std::cout<<"TRAJECTORY_VISIBILITY_PROFILE "<<QJsonDocument(state->report).toJson(QJsonDocument::Compact).constData()<<std::endl;
        qApp->exit(passed?0:1);
    };
    QObject::connect(timer,&QTimer::timeout,&widget,[window,state,finish]() {
        if(!window || state->clock.elapsed()>120000) {finish(false,"Visibility regression timed out");return;}
        auto* viewport=window->findChild<RobotViewport*>();if(!viewport)return;
        auto* start=window->findChild<QPushButton*>("nativeRobotRunProgramStart");
        auto* pause=window->findChild<QPushButton*>("nativeRobotRunProgramPause");
        auto* trace=window->findChild<QCheckBox*>("nativeRobotRunTcpTrace");
        if(state->stage==0) {
            if(state->clock.elapsed()<1500)return;
            for(auto* action:window->findChildren<QAction*>()) if(action->actionGroup() &&
                action->objectName()==QStringLiteral("nativeProgramRunWorkbench")) {action->trigger();break;}
            auto* combo=window->findChild<QComboBox*>("nativeRobotRunProgramCombo");if(!combo || !trace || !start || !pause){finish(false,"Run controls unavailable");return;}
            state->panel=combo->parentWidget();state->id=qEnvironmentVariable("RWS_PROFILE_TRAJECTORY_ID");
            const int index=combo->findData(state->id);if(index<0){finish(false,"Regression trajectory missing");return;}
            combo->setCurrentIndex(index);state->library=state->id.mid(QStringLiteral("rws.trajectory.").size());
            auto* interpolation=window->findChild<QComboBox*>("nativeRobotRunInterpolationMode");
            const auto requested=qEnvironmentVariable("RWS_PROFILE_INTERPOLATION","linear");
            if(!interpolation || interpolation->findData(requested)<0){finish(false,"Interpolation mode unavailable");return;}
            interpolation->setCurrentIndex(interpolation->findData(requested));
            state->report["interpolation"]=requested;
            window->findChild<QPushButton*>("nativeRobotRunProgramPrepare")->click();state->stage=1;return;
        }
        if(state->stage==1) {
            if(!start->isEnabled()) {
                auto* prepare=window->findChild<QPushButton*>("nativeRobotRunProgramPrepare");
                auto* status=window->findChild<QLabel*>("nativeRobotRunProgramStatus");
                if(prepare && prepare->isEnabled() && status)finish(false,status->text());
                return;
            }
            state->prepared=state->panel->property("programDemoReport").toByteArray();
            if(state->prepared.isEmpty()){finish(false,"Prepared path unavailable");return;}
            trace->setChecked(true);
            if(!viewport->endEffectorTraceState().value("enabled").toBool()){finish(false,"TCP checkbox failed to enable trace before playback");return;}
            start->click();state->step.start();state->stage=2;return;
        }
        if(state->step.elapsed()<400)return;
        QString error;
        const auto time=state->panel->property("trajectoryPlaybackTime").toDouble();
        const auto tcp=viewport->endEffectorTraceState();
        const auto prepared=state->panel->property("programDemoReport").toByteArray();
        state->report[QStringLiteral("stage_%1").arg(state->stage)]=QJsonObject{
            {"time",time},{"previous_time",state->time},{"tcp",tcp},
            {"previous_revision",state->revision},{"previous_count",state->count},
            {"pause_enabled",pause->isEnabled()}};
        if(state->stage>=2 && state->stage<=5 && prepared!=state->prepared) {finish(false,"Visibility discarded prepared path");return;}
        if(state->stage==2) {
            state->time=time;state->revision=tcp.value("revision").toDouble();state->count=tcp.value("point_count").toDouble();
            if(!window->setTrajectoryVisibility(state->library,false,error)){finish(false,error);return;}
            if(!viewport->trajectoryPreviewPoints().empty() || !pause->isEnabled()){finish(false,"Hide did not isolate reference geometry");return;}
            state->step.restart();state->stage=3;return;
        }
        if(state->stage==3 || state->stage==4) {
            if(time<=state->time || !pause->isEnabled() || !tcp.value("enabled").toBool() ||
                tcp.value("revision").toDouble()!=state->revision || tcp.value("point_count").toDouble()<=state->count) {
                finish(false,"Reference visibility stopped playback or reset TCP trace");return;
            }
            state->report[state->stage==3?"hidden_playback_and_trace_continue":"shown_playback_and_trace_continue"]=true;
            if(state->stage==3) {
                if(!viewport->trajectoryPreviewPoints().empty()){finish(false,"Hidden reference reappeared during repaint");return;}
                if(!window->setTrajectoryVisibility(state->library,true,error) || viewport->trajectoryPreviewPoints().empty()){finish(false,"Show did not restore reference curve");return;}
                state->time=time;state->count=tcp.value("point_count").toDouble();state->step.restart();state->stage=4;return;
            }
            pause->click();state->time=state->panel->property("trajectoryPlaybackTime").toDouble();
            state->count=tcp.value("point_count").toDouble();
            if(!window->setTrajectoryVisibility(state->library,false,error) || !window->setTrajectoryVisibility(state->library,true,error)){finish(false,error);return;}
            state->step.restart();state->stage=5;return;
        }
        if(state->stage==5) {
            if(time!=state->time || !pause->isEnabled() || !tcp.value("enabled").toBool() ||
                tcp.value("revision").toDouble()!=state->revision || tcp.value("point_count").toDouble()!=state->count){finish(false,"Visibility changed paused playback or TCP history");return;}
            state->report["paused_visibility_preserves_preparation_and_time"]=true;
            pause->click();state->step.restart();state->stage=6;return;
        }
        if(state->stage==6) {
            if(time<=state->time){finish(false,"Resume after visibility toggle failed");return;}
            const auto references=viewport->trajectoryPreviewPoints().size();trace->setChecked(false);
            if(viewport->endEffectorTraceState().value("enabled").toBool() || references==0 || viewport->trajectoryPreviewPoints().size()!=references){finish(false,"TCP switch changed reference curve");return;}
            state->report["tcp_switch_independent_of_reference"]=true;
            // Source deletion remains an execution change and must invalidate.
            if(!viewport->deleteStoredTrajectory(state->library,error) || !window->commitSdkSceneChanges(error)){finish(false,error);return;}
            if(!state->panel->property("programDemoReport").toByteArray().isEmpty() || pause->isEnabled()){finish(false,"Source deletion failed to invalidate execution");return;}
            state->report["source_deletion_still_invalidates"]=true;
            finish(true,"Reference visibility preserves native execution and independent TCP history");
        }
    });timer->start();
}
