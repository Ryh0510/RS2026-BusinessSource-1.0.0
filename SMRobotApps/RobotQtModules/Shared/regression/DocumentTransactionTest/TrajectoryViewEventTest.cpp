#include "RobotQtViewerDocumentController.h"
#include "RobotQtViewerEventHub.h"
#include <SimulationProject/ProjectDocumentService.h>
#include <QCoreApplication>
#include <QJsonDocument>
#include <QJsonObject>
#include <iostream>
#include <stdexcept>
using namespace robot_qt_viewer;
using namespace simulation_project;
int main(int argc,char** argv)
{
    QCoreApplication application(argc,argv);
    ProjectSession session;RobotQtViewerEventHub hub;RobotQtViewerDocumentController controller(session,hub);
    QObject receiver;int views=0,documents=0,dirty=0;
    hub.subscribe(RobotQtViewerEventKind::ProjectViewChanged,&receiver,[&](const auto&){++views;});
    hub.subscribe(RobotQtViewerEventKind::ProjectDocumentChanged,&receiver,[&](const auto&){++documents;});
    hub.subscribe(RobotQtViewerEventKind::ProjectDirtyChanged,&receiver,[&](const auto&){++dirty;});
    const auto check=[](bool ok,const char* message){if(!ok)throw std::runtime_error(message);std::cout<<"[OK] "<<message<<'\n';};
    const auto result=controller.mutateProject("trajectoryVisibility",ProjectDirtyPolicy::UserEdit,
        [](ProjectDocumentService& service,bool& changed,std::string&){
            ProjectExtensionDesc state;state.key="rws.active_trajectory";state.serializedPayload="{\"id\":\"test\",\"hidden\":true}";
            service.document().extensions.push_back(state);changed=true;return true;
        },ProjectChangeDomain::View);
    check(result.success && result.changed && session.isDirty(),"Reference visibility persists and marks project dirty");
    check(views==1 && documents==0 && dirty==1,"Visibility emits a view event without an execution-invalidating document event");
    check(controller.revision()==1 && result.projectChange.domains==std::vector<ProjectChangeDomain>{ProjectChangeDomain::View},"View commit retains transaction revision and domain");
    controller.mutateProject("geometry",ProjectDirtyPolicy::UserEdit,
        [](ProjectDocumentService&,bool& changed,std::string&){changed=true;return true;});
    check(documents==1 && views==1,"Ordinary source changes retain document notifications");
    const auto revision = controller.revision();
    const ProjectExtensionDesc trajectory{"rws.trajectory.collision-result", 1, "{\"collision_review_passed\":true}"};
    check(!controller.appendRunTrajectory("collisionOptimization", revision - 1, trajectory).success && documents == 1,
        "Stale collision review cannot append a trajectory or publish a change");
    const auto append = controller.appendRunTrajectory("collisionOptimization", revision, trajectory);
    check(append.success && append.changed && documents == 2 && session.isDirty(),
        "Qualified result append publishes a dirty document transaction");
    check(append.projectChange.affectedIds == std::vector<std::string>{trajectory.key},
        "Result transaction identifies exactly the new trajectory");
    check(!controller.appendRunTrajectory("collisionOptimization", controller.revision(), trajectory).success && documents == 2,
        "Duplicate result append cannot overwrite project data");
    const ProjectExtensionDesc next{"rws.trajectory.repaired", 1, "{\"collision_review_passed\":false}"};
    const auto handoff = controller.appendRunTrajectory("collisionOptimization", controller.revision(), next, true);
    check(handoff.success && documents == 3 && handoff.projectChange.affectedIds ==
        std::vector<std::string>{next.key, "rws.coating_trajectory"}, "Result and coating selection commit together");
    const auto& reference = session.document().extensions.back();
    check(reference.key == "rws.coating_trajectory" && QJsonDocument::fromJson(
        QByteArray::fromStdString(reference.serializedPayload)).object().value("id") == "repaired",
        "Coating uses the result library id for analysis including intermediate results");
    RobotQtViewerEventKind kind;
    check(robotQtViewerEventKindFromName("ProjectViewChanged",kind) && kind==RobotQtViewerEventKind::ProjectViewChanged,"View event survives configuration serialization");
    return 0;
}
