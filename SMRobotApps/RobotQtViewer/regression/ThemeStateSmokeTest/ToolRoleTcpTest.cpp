#include "SceneEntitySemantics.h"
#include "MountedToolConversion.h"
#include "SceneEntityWorkflowController.h"
#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerDocumentController.h"
#include "RobotQtViewerEventHub.h"
#include "RobotQtViewerOperationStatus.h"
#include "RobotQtViewerSelectionModel.h"
#include "RobotQtViewerViewportPreviewState.h"
#include "TcpDefinitionDialog.h"
#include "ToolTcpFrames.h"
#include <QTimer>
#include <optional>
#include <QApplication>
#include "ProjectScene.h"
#include <SimulationProject/ProjectDocumentService.h>
#include "UserCoordinateFrame.h"
#include "PlanningDataSource.h"
#include "SceneExplorerViewModelBuilder.h"
#include "SceneSelectionController.h"
#include "ToolAssetEditorWidget.h"
#include "ToolTransformEditorWidget.h"
#include <QDoubleSpinBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QPushButton>
#include <QOffscreenSurface>
#include <QOpenGLContext>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <stdexcept>
#include <limits>
#include <algorithm>

namespace {
void require(bool condition, const char* message) { if(!condition) throw std::runtime_error(message); }
}
void verifyToolRolesAndTcp()
{
    using namespace robot_qt_viewer;
    Eigen::Isometry3d fanuc, abb, generic;
    require(tcpPoseFromValues("fanuc", {100, 200, 300, 0, 0, 90, 0}, fanuc), "FANUC pose must parse");
    require(tcpPoseFromValues("abb", {100, 200, 300, std::sqrt(.5), 0, 0, std::sqrt(.5)}, abb), "ABB pose must parse");
    require(tcpPoseFromValues("generic", {100, 200, 300, 0, 0, 90, 0}, generic), "Generic pose must parse");
    require(fanuc.matrix().isApprox(abb.matrix(), 1e-12) && fanuc.matrix().isApprox(generic.matrix(), 1e-12),
        "FANUC WPR, ABB quaternion and generic RPY must represent the same pose");
    require((fanuc * Eigen::Vector3d::UnitX()).isApprox(Eigen::Vector3d(.1, 1.2, .3), 1e-12),
        "Controller XYZ uses millimeters and R=90 rotates X onto Y");
    require(!tcpPoseFromValues("abb", {0,0,0,0,0,0,0}, abb), "Zero ABB quaternion must be rejected");
    require(!tcpPoseFromValues("generic", {std::numeric_limits<double>::infinity(),0,0,0,0,0,0}, generic),
        "Non-finite TCP must be rejected");
    for(const auto& mode : {"fanuc", "abb", "generic"}) {
        require(tcpPoseFromValues(mode, tcpPoseToValues(mode, fanuc), generic) &&
                generic.matrix().isApprox(fanuc.matrix(), 1e-12), "TCP conversion must round-trip");
    }
    for(int i=0; i<6; ++i) {
        const auto offset = tcpWithSprayOffset(fanuc,i,200);
        const Eigen::Vector3d expected = fanuc.translation() + fanuc.linear().col(i/2)*(i%2 ? -.2 : .2);
        require(offset.translation().isApprox(expected,1e-12) && offset.linear().isApprox(fanuc.linear()),
            "Spray distance must translate along each signed local TCP axis and preserve posture");
    }
    require(tcpWithSprayOffset(fanuc,4,0).matrix().isApprox(fanuc.matrix()), "Zero distance must preserve TCP");
    TcpDefinitionDialog spray(tcpTransformDesc(fanuc), {{"asset_mount",Eigen::Isometry3d::Identity()}}, "fanuc", "asset_mount");
    std::vector<Eigen::Isometry3d> drafts;
    bool cleared=false, controlsAvailable=false;
    spray.enableSprayOffset({},[&](const auto& pose){drafts.push_back(tcpTransformMatrix(pose));},[&]{cleared=true;});
    QTimer::singleShot(0,&spray,[&] {
        auto* panel=qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if(!panel) {
            for(auto* child : spray.findChildren<QDialog*>()) if(child->isVisible()) panel=child;
        }
        if(!panel || panel==&spray) return;
        auto* distance=panel->findChild<QDoubleSpinBox*>("tcpSprayDistanceMm");
        auto* axis=panel->findChild<QComboBox*>("tcpSprayLocalAxis");
        controlsAvailable=distance && axis;
        if(controlsAvailable) { distance->setValue(350); axis->setCurrentIndex(1); }
        panel->reject();
    });
    // Bound a regression without a dialog in case the modal control never appears.
    QTimer::singleShot(1000,&spray,[&] { for(auto* dialog : spray.findChildren<QDialog*>()) dialog->reject(); });
    auto* sprayButton=spray.findChild<QPushButton*>("tcpSprayOffset");
    require(sprayButton!=nullptr,"Spray offset entry must exist");
    sprayButton->click();
    require(controlsAvailable && drafts.size()>=3 && cleared &&
        drafts.back().matrix().isApprox(tcpWithSprayOffset(fanuc,1,350).matrix(),1e-10),
        "Spray draft must update before Apply and Cancel must clear it");
    simulation_project::AttachmentFunctionalFrameDesc sourceTcp;
    sourceTcp.id = "existing_tcp";
    sourceTcp.name = "Existing TCP";
    sourceTcp.frameType = "tcp";
    auto sourcePose = fanuc;
    sourcePose.translation().y() += 0.12;
    sourceTcp.assetMountToFrame = tcpTransformDesc(sourcePose);
    auto manualPose = fanuc;
    manualPose.translation().x() = 0.381;
    const auto convertedPose = tcpWithSprayOffset(sourcePose, 1, 350);
    // Exercise both final outcomes after applying the same conversion to a new draft.
    for(bool confirm : {false, true}) {
        std::optional<Eigen::Isometry3d> marker;
        std::optional<Eigen::Isometry3d> confirmedPose;
        TcpDefinitionDialog draft(tcpTransformDesc(fanuc), {{"asset_mount", Eigen::Isometry3d::Identity()}},
            "fanuc", "asset_mount");
        draft.enableSprayOffset({sourceTcp}, [&](const auto& value) { marker = tcpTransformMatrix(value); },
            [&] { marker.reset(); }, true);
        QObject::connect(&draft, &QDialog::accepted, &draft, [&] {
            confirmedPose = tcpTransformMatrix(draft.assetToTcp());
        });
        const auto markerAt = [&](const Eigen::Isometry3d& pose) {
            return marker && marker->matrix().isApprox(pose.matrix(), 1e-9);
        };
        auto* draftOffset = draft.findChild<QPushButton*>("tcpSprayOffset");
        auto* draftX = draft.findChild<QDoubleSpinBox*>("tcpValue0");
        auto* draftButtons = draft.findChild<QDialogButtonBox*>("definitionButtons");
        require(draftOffset && draftX && draftButtons, "New TCP must expose draft and conversion controls");
        draft.show();
        require(markerAt(fanuc) && !confirmedPose, "Opening New TCP must show its initial draft before opening the spray converter");
        draftX->setValue(381);
        require(markerAt(manualPose) && !confirmedPose, "Manual TCP input must move the draft without confirming it");

        const auto tryConversion = [&](bool apply) {
            bool updatedLive = false;
            QTimer prompt;
            prompt.setSingleShot(true);
            QObject::connect(&prompt, &QTimer::timeout, &draft, [&] {
                auto* panel = draft.findChild<QDialog*>("tcpSprayOffsetDialog");
                if(!panel) {
                    for(auto* child : draft.findChildren<QDialog*>()) child->reject();
                    return;
                }
                auto* source = panel->findChild<QComboBox*>("tcpSpraySource");
                auto* axis = panel->findChild<QComboBox*>("tcpSprayLocalAxis");
                auto* distance = panel->findChild<QDoubleSpinBox*>("tcpSprayDistanceMm");
                auto* buttons = panel->findChild<QDialogButtonBox*>();
                if(!source || !axis || !distance || !buttons) {
                    panel->reject();
                    return;
                }
                bool matched = markerAt(tcpWithSprayOffset(manualPose, 4, 200));
                source->setCurrentIndex(1);
                matched &= markerAt(tcpWithSprayOffset(sourcePose, 4, 200));
                distance->setValue(350);
                matched &= markerAt(tcpWithSprayOffset(sourcePose, 4, 350));
                axis->setCurrentIndex(1);
                updatedLive = matched && markerAt(convertedPose) && !confirmedPose &&
                    tcpTransformMatrix(draft.assetToTcp()).matrix().isApprox(manualPose.matrix(), 1e-9);
                buttons->button(apply ? QDialogButtonBox::Ok : QDialogButtonBox::Cancel)->click();
            });
            prompt.start(0);
            draftOffset->click();
            require(updatedLive, "Source, distance and direction must each move only the preview before Apply");
        };
        tryConversion(false);
        require(markerAt(manualPose) && !confirmedPose, "Canceling conversion must restore the new TCP's draft marker");
        tryConversion(true);
        require(markerAt(convertedPose) && !confirmedPose &&
            tcpTransformMatrix(draft.assetToTcp()).matrix().isApprox(convertedPose.matrix(), 1e-9),
            "Apply must keep the converted draft visible and leave the editor unconfirmed");
        draftButtons->button(confirm ? QDialogButtonBox::Ok : QDialogButtonBox::Cancel)->click();
        require(!marker, "Closing the new TCP editor must clear the temporary marker");
        if(confirm) {
            require(confirmedPose && confirmedPose->matrix().isApprox(convertedPose.matrix(), 1e-9),
                "Only final confirmation must return the converted pose for saving");
        } else {
            require(!confirmedPose, "Canceling New TCP must discard even an applied conversion");
        }
    }

    auto referenceToAsset = Eigen::Isometry3d::Identity();
    referenceToAsset.translation() = Eigen::Vector3d(.4, -.2, .1);
    referenceToAsset.linear() = Eigen::AngleAxisd(.7, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    TcpDefinitionDialog dialog(tcpTransformDesc(fanuc), {{"flange", referenceToAsset}, {"ee_link", Eigen::Isometry3d::Identity()}},
        "fanuc", "flange");
    auto* mode = dialog.findChild<QComboBox*>("tcpConvention");
    auto* reference = dialog.findChild<QComboBox*>("tcpReference");
    require(mode && reference, "TCP convention and reference selectors must exist");
    mode->setCurrentIndex(mode->findData("abb"));
    reference->setCurrentText("ee_link");
    mode->setCurrentIndex(mode->findData("generic"));
    require(tcpTransformMatrix(dialog.assetToTcp()).matrix().isApprox(fanuc.matrix(), 1e-7),
        "Switching manufacturer and flange reference must preserve TCP despite nonzero mount offset");
    for(double pitch : {-90.0, 90.0, -89.999999, 89.999999}) {
        const std::array<double,7> input{-96,54.241,1219.8,-69.57826446,pitch,180,0};
        Eigen::Isometry3d target;
        require(tcpPoseFromValues("fanuc",input,target), "Singular TCP input must parse");
        const auto storedPose=tcpTransformDesc(target);
        require(tcpTransformMatrix(storedPose).matrix().isApprox(target.matrix(),1e-9),
            "TCP storage must preserve rotation at and near gimbal lock");
        TcpDefinitionDialog reopened(storedPose,{{"flange",Eigen::Isometry3d::Identity()}},"fanuc","flange");
        require(reopened.restoreDefinitionValues(input), "Matching saved input must restore");
        require(reopened.definitionValues()==input, "Reopening must retain entered WPR including R=180");
        auto stale=input; stale[0]+=1;
        require(!reopened.restoreDefinitionValues(stale), "Stale display values must not override actual TCP");
        reopened.findChild<QComboBox*>("tcpConvention")->setCurrentIndex(1);
        reopened.findChild<QComboBox*>("tcpConvention")->setCurrentIndex(0);
        require(tcpTransformMatrix(reopened.assetToTcp()).matrix().isApprox(target.matrix(),1e-7),
            "Convention switching must preserve singular TCP rotation");
    }
    ToolAssetEditorWidget assetEditor;
    TcpDefinitionDialog frameDialog({}, {{"WORLD", Eigen::Isometry3d::Identity()}}, "generic", "WORLD");
    int applied = 0;
    simulation_project::TransformDesc appliedFrame;
    frameDialog.setUserFrameApplyHandler([&](const simulation_project::TransformDesc& value) {
        ++applied; appliedFrame = value; return true;
    });
    frameDialog.show();
    auto* buttons = frameDialog.findChild<QDialogButtonBox*>("definitionButtons");
    require(buttons != nullptr, "User frame must expose apply and close buttons");
    buttons->button(QDialogButtonBox::Ok)->click();
    require(applied == 1 && frameDialog.isVisible(), "Applying a user frame must keep the dialog open");
    frameDialog.findChild<QDoubleSpinBox*>("tcpValue0")->setValue(379);
    buttons->button(QDialogButtonBox::Ok)->click();
    require(applied == 2 && frameDialog.isVisible() && std::abs(appliedFrame.x-.379)<1e-10,
        "User frame must support repeated applies with millimeter conversion");
    buttons->button(QDialogButtonBox::Cancel)->click();
    require(!frameDialog.isVisible(), "Only explicit close must dismiss the user frame dialog");
    require(assetEditor.findChild<QComboBox*>("tcpConvention") != nullptr,
        "The existing asset definition panel must expose the TCP format dropdown");
    ToolTransformEditorWidget inlineTcp("TCP");
    inlineTcp.setTcpConventionEnabled(true);
    inlineTcp.setTransform(tcpTransformDesc(fanuc));
    auto* inlineMode = inlineTcp.findChild<QComboBox*>("tcpConvention");
    for(const auto* convention : {"abb", "fanuc", "generic"}) {
        inlineMode->setCurrentIndex(inlineMode->findData(convention));
        require(tcpTransformMatrix(inlineTcp.transform()).matrix().isApprox(fanuc.matrix(), 1e-7),
            "Inline TCP format switching must preserve pose and millimeter units");
    }

    simulation_project::ProjectDocument doc;
    simulation_project::RobotDesc robot; robot.id = "robot"; robot.name = "Robot"; robot.sourcePath = "robot.urdf"; robot.sourceType = "urdf";
    doc.robots.push_back(robot);
    simulation_project::RobotMountDesc mount; mount.id = "mount"; mount.name = "Mount"; mount.robotId = "robot"; mount.linkName = "ee_link";
    doc.robotMounts.push_back(mount);
    simulation_project::SceneObjectDesc gun; gun.id = "gun"; gun.name = "Gun"; gun.objectType = "workpiece"; gun.sourcePath = "gun.stl";
    gun.visible = false; gun.collisionEnabled = false;
    doc.objects.push_back(gun);
    auto part = gun; part.id = "part"; part.name = "Part"; part.visible = true; part.collisionEnabled = true; doc.objects.push_back(part);
    simulation_project::AttachmentAssetDesc asset; asset.id = "gun_asset"; asset.name = "Gun asset"; asset.assetKind = "tool";
    asset.assetType = "workpiece"; asset.visualPath = "gun.stl"; doc.attachmentAssets.push_back(asset);
    simulation_project::MountedAttachmentDesc attachment; attachment.id = "gun_attachment"; attachment.name = "Gun installed";
    attachment.assetId = asset.id; attachment.mountFrameId = mount.id; attachment.sourceObjectId = gun.id;
    doc.mountedAttachments.push_back(attachment);
    require(sceneObjectRole(doc, gun) == "tool" && sceneObjectRole(doc, part) == "workpiece",
        "Legacy source workpiece subtype must not misclassify a mounted gun as a workpiece");
    simulation_project::ProjectSession session; session.setDocument(doc, {}, false, false);
    RobotQtViewerEventHub hub;
    RobotQtViewerDocumentController documents(session, hub);
    RobotQtViewerSelectionModel selection(hub);
    RobotQtViewerViewportPreviewState preview(hub);
    RobotQtViewerOperationStatusStore status(hub);
    RobotQtViewerDocumentContext context(session, documents, selection, preview, hub, status);
    SceneEntityWorkflowController workflow(context);
    const auto roleResult = workflow.setEntityRole(SceneEntityKind::MountedAttachment, "gun_attachment", "workpiece");
    require(roleResult.success, roleResult.message.toStdString().c_str());
    require(sceneObjectRole(session.document(), session.document().objects.front()) == "workpiece", "Role change must reach source and installed view");
    require(workflow.setEntityRole(SceneEntityKind::Object, "part", "tool").success, "Standalone item role must be editable");
    require(workflow.setEntityRole(SceneEntityKind::Object, "part", "workpiece").success, "Standalone item can become a workpiece again");
    doc = session.document();
    auto other = attachment; other.id = "other_attachment"; other.sourceObjectId.clear(); doc.mountedAttachments.push_back(other);
    session.setDocument(doc, {}, false, false);
    require(workflow.setMountedTcp("gun_attachment", tcpTransformDesc(fanuc), "abb", "flange").success,
        "Installed tool TCP must be writable");
    const auto& installed = session.document().mountedAttachments.front();
    require(installed.assetId != asset.id && session.document().mountedAttachments.back().assetId == asset.id,
        "Editing instance TCP must isolate a shared definition");
    require(sceneObjectRole(session.document(), session.document().objects.front()) == "tool", "Setting TCP must mark the gun as a tool");
    const auto& stored = session.document().attachmentAssets.back().functionalFrames;
    require(stored.size() == 1 && stored.front().primary && stored.front().frameType == "tcp" &&
            tcpTransformMatrix(stored.front().assetMountToFrame).matrix().isApprox(fanuc.matrix(), 1e-12),
        "TCP must persist as canonical asset-local transform");
    QTemporaryDir directory;
    require(directory.isValid(), "TCP serialization fixture needs a directory");
    QFile mesh(directory.filePath("new_part.stl"));
    require(mesh.open(QIODevice::WriteOnly), "Import regression needs a mesh");
    mesh.write("solid part\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid part\n");
    mesh.close();
    const auto imported = workflow.importSceneObjectFromPath(
        std::filesystem::path(mesh.fileName().toStdWString()), "workpiece", SceneObjectImportUnit::Meters);
    require(imported.success, "Importing another workpiece after binding a gun must succeed");
    require(session.document().mountedAttachments.size() == 2 &&
        session.document().mountedAttachments.front().sourceObjectId == "gun" &&
        !session.document().objects.front().visible &&
        sceneObjectRole(session.document(), session.document().objects.front()) == "tool",
        "Workpiece import must preserve gun ownership and hidden source state");
    const auto path = std::filesystem::path(directory.path().toStdWString()) / "tcp.sys.json";
    std::string error;
    require(session.saveToPath(path, true, &error), "TCP and role must save");
    simulation_project::ProjectSession loaded;
    require(loaded.loadFromPath(path, nullptr, &error) && loaded.document().extensions.size() == 1 &&
        loaded.document().attachmentAssets.back().functionalFrames.front().frameType == "tcp" &&
        sceneObjectRole(loaded.document(), loaded.document().objects.front()) == "tool", "TCP and roles must survive reopening");
    const auto& reopenedDocument = loaded.document();
    const simulation_project::ProjectDocumentService reopenedService(reopenedDocument);
    const auto* reopenedTool = reopenedService.findMountedAttachment("gun_attachment");
    require(reopenedTool && reopenedService.findAttachmentAsset(reopenedTool->assetId) &&
        reopenedService.findRobotMount(reopenedTool->mountFrameId),
        "Read-only project must resolve installed tool, asset and mount after reopening for TCP editing");

    auto multiple = session.document();
    auto& tcpFrames = multiple.attachmentAssets.back().functionalFrames;
    tcpFrames.front().primary = false;
    auto second = tcpFrames.front();
    second.id += "_spray"; second.name = "spray"; second.primary = true;
    tcpFrames.push_back(second);
    session.setDocument(multiple,{},false,false);
    const auto offset = tcpWithSprayOffset(fanuc,0,200);
    require(workflow.setMountedTcp("gun_attachment", tcpTransformDesc(offset), "fanuc", "flange").success,
        "Mounted edit must accept a selected secondary TCP");
    const auto& after = session.document().attachmentAssets.back().functionalFrames;
    require(after.size()==2 && !after[0].primary && after[1].primary && after[1].id==second.id &&
        tcpTransformMatrix(after[0].assetMountToFrame).matrix().isApprox(fanuc.matrix()) &&
        tcpTransformMatrix(after[1].assetMountToFrame).matrix().isApprox(offset.matrix()),
        "Mounted edit must preserve other TCPs and update the selected frame in place");
    simulation_project::ProjectSession roundTrip;
    require(session.saveToPath(path,true,&error) && roundTrip.loadFromPath(path,nullptr,&error) &&
        roundTrip.document().attachmentAssets.back().functionalFrames.at(1).id==second.id &&
        roundTrip.document().attachmentAssets.back().functionalFrames.at(1).primary,
        "Multi-TCP selection must survive saving and reopening");
    // Exercise real scene nodes: ViewportReloaded re-applies the inactive
    // coating view after import, which used to reveal every hidden source.
    QSurfaceFormat format; format.setVersion(3, 3); format.setProfile(QSurfaceFormat::CoreProfile);
    QOffscreenSurface surface; surface.setFormat(format); surface.create();
    QOpenGLContext gl; gl.setFormat(format);
    require(gl.create() && gl.makeCurrent(&surface), "Visibility regression requires OpenGL");
    QFile urdf(directory.filePath("robot.urdf"));
    require(urdf.open(QIODevice::WriteOnly), "Visibility regression needs a robot");
    urdf.write("<robot name=\"test\"><link name=\"ee_link\"/></robot>"); urdf.close();
    auto runtimeDoc = loaded.document();
    runtimeDoc.robots.front().sourcePath = urdf.fileName().toStdString();
    for(auto& object : runtimeDoc.objects) object.sourcePath = mesh.fileName().toStdString();
    for(auto& definition : runtimeDoc.attachmentAssets) definition.visualPath = mesh.fileName().toStdString();
    ProjectScene scene;
    scene.setProjectDocument(runtimeDoc, std::filesystem::path(directory.path().toStdWString()));
    require(scene.initialize(), "Visibility regression scene must initialize");
    auto expectHidden = [&] {
        bool visible = true;
        require(scene.sceneObjectVisible("gun", visible) && !visible,
            "Mounted gun source must stay hidden after coating state restoration");
    };
    expectHidden();
    scene.setCoatingAnalysisView(false); expectHidden();
    scene.setCoatingModelVisible("gun", true); expectHidden();
    scene.setCoatingModelVisibilities({{"gun", true}}); expectHidden();
    scene.clearCoatingModelVisibility("gun"); expectHidden();
    scene.setCoatingAnalysisView(true); scene.setCoatingAnalysisView(false); expectHidden();
    bool visible = false;
    require(scene.sceneObjectVisible(imported.entityId.toStdString(), visible) && visible,
        "Imported workpiece must remain visible while mounted gun source stays hidden");
    auto frameDoc=runtimeDoc;
    const auto originalPart=frameDoc.objects[1].transform;
    simulation_project::TransformDesc user;
    user.x=1; user.y=2; user.yaw=1.5707963267948966;
    const auto matrix=coordinateTransform(user);
    changeUserCoordinateFrame(frameDoc,user);
    require(coordinateTransform(frameDoc.objects[1].transform).matrix().isApprox(
        (matrix*coordinateTransform(originalPart)).matrix(),1e-10), "User frame must move workpieces by rigid composition");
    require(coordinateTransform(frameDoc.objects.front().transform).matrix().isApprox(
        coordinateTransform(runtimeDoc.objects.front().transform).matrix(),1e-10), "Mounted gun source must not move with user frame");
    changeUserCoordinateFrame(frameDoc,user);
    require(coordinateTransform(frameDoc.objects[1].transform).matrix().isApprox(
        (matrix*coordinateTransform(originalPart)).matrix(),1e-10), "Repeated absolute frame update must not accumulate transforms");
    const auto localPart=sceneObjectEditTransform(frameDoc,frameDoc.objects[1]);
    require(coordinateTransform(localPart).matrix().isApprox(coordinateTransform(originalPart).matrix(),1e-10),
        "Workpiece inspector must display USER coordinates rather than WORLD");
    auto movedLocal=localPart; movedLocal.x+=.05;
    const auto movedWorld=sceneObjectWorldTransform(frameDoc,frameDoc.objects[1],movedLocal);
    require((coordinateTransform(movedWorld).translation()-coordinateTransform(frameDoc.objects[1].transform).translation())
        .isApprox(Eigen::Vector3d(0,.05,0),1e-10), "Moving USER X must follow rotated USER axis");
    require(coordinateTransform(sceneObjectWorldTransform(frameDoc,frameDoc.objects[1],localPart)).matrix()
        .isApprox(coordinateTransform(frameDoc.objects[1].transform).matrix(),1e-10),
        "Opening and applying unchanged workpiece editor must not move it");
    require(coordinateTransform(sceneObjectEditTransform(frameDoc,frameDoc.objects.front())).matrix()
        .isApprox(coordinateTransform(frameDoc.objects.front().transform).matrix(),1e-10),
        "Mounted gun must not use workpiece USER editing");
    require(scene.applyUserCoordinateFrameDocument(frameDoc), "User frame must apply without reloading the scene");
    frameDoc = scene.runtimeDocumentSnapshot();
    require(coordinateTransform(userCoordinateFrame(frameDoc)).matrix().isApprox(matrix.matrix(),1e-10),
        "Live scene snapshot must preserve the applied user frame for saving");
    require(coordinateTransform(frameDoc.objects[1].transform).matrix().isApprox(
        (matrix*coordinateTransform(originalPart)).matrix(),1e-10), "Live workpiece must follow applied frame");
    expectHidden();
    PlanningDataSnapshot pathSnapshot;
    pathSnapshot.modelObjectId="part"; pathSnapshot.modelPath="part.stl";
    spraytrajectory::SpraySegment segment; segment.points.emplace_back();
    segment.points.front().tcpPose.translation()=Eigen::Vector3d(.2,.3,.4);
    segment.points.front().jointValues={1,2,3};
    pathSnapshot.trajectory.segments.push_back(segment);
    PlanningDataSnapshot worldPath;
    require(planningDataToWorld(pathSnapshot,frameDoc,worldPath),"Local trajectory must resolve through moved workpiece");
    require(worldPath.trajectory.segments.front().points.front().tcpPose.matrix().isApprox(
        (matrix*coordinateTransform(originalPart)*segment.points.front().tcpPose).matrix(),1e-10),
        "Workpiece and trajectory must share the user frame");
    PlanningDataSource paths; paths.publish(worldPath); paths.rebaseUserFrame(matrix.inverse());
    require(paths.snapshot().trajectory.segments.front().points.front().jointValues.empty(),
        "Moving a frame must invalidate cached joint solutions");
    session.setDocument(frameDoc,{},false,false);
    const auto frameImport=workflow.importSceneObjectFromPath(std::filesystem::path(mesh.fileName().toStdWString()),"workpiece",SceneObjectImportUnit::Meters);
    require(frameImport.success && coordinateTransform(session.document().objects.back().transform).matrix().isApprox(matrix.matrix(),1e-10),
        "New workpiece must import at user origin");
    require(session.saveToPath(path,true,&error) && loaded.loadFromPath(path,nullptr,&error), "User frame must save and reopen");
    require(coordinateTransform(userCoordinateFrame(loaded.document())).matrix().isApprox(matrix.matrix(),1e-10),
        "Saved user frame must retain translation and rotation");
    auto managed=loaded.document();
    require(!coordinateFrameVisible(managed,"world") && !coordinateFrameVisible(managed,"user") &&
        coordinateFrameVisible(managed,"tcp:gun_attachment"),
        "World and user frames default hidden while TCP visibility is preserved");
    setCoordinateFrameState(managed,"user",false,false);
    setCoordinateFrameState(managed,"world",false,true);
    setCoordinateFrameState(managed,"tcp:gun_attachment",false,false);
    require(!coordinateFrameVisible(managed,"user") && !coordinateFrameVisible(managed,"world") &&
        !coordinateFrameDeleted(managed,"world"), "World frame can hide but cannot be deleted");
    const auto tree=buildSceneExplorerViewModel(managed,{},{});
    int frameChildren=0;
    for(const auto& node:tree.nodes) if(node.parentNodeId==QStringLiteral("group:coordinateFrames")) ++frameChildren;
    require(frameChildren>=3,"Coordinate manager must contain user, world and installed TCP frames");
    // Exercise ordinary Save as well as explicit Save As V3, including a later show operation.
    session.setDocument(managed,{},true,false);
    require(session.saveToPath(path,false,&error) && loaded.loadFromPath(path,nullptr,&error),
        "Ordinary save must retain hidden coordinate frames");
    for(const auto& id : {"user", "world", "tcp:gun_attachment"})
        require(!coordinateFrameVisible(loaded.document(),id) && !coordinateFrameDeleted(loaded.document(),id),
            "Hidden frames must remain hidden and defined after ordinary save/reopen");
    auto shown=loaded.document();
    setCoordinateFrameState(shown,"world",true,false);
    session.setDocument(shown,path,true,false);
    require(session.saveToPath(path,false,&error) && loaded.loadFromPath(path,nullptr,&error),
        "Updated frame visibility must overwrite saved state");
    require(coordinateFrameVisible(loaded.document(),"world") && !coordinateFrameVisible(loaded.document(),"user") &&
        !coordinateFrameVisible(loaded.document(),"tcp:gun_attachment"),
        "Showing one frame must preserve the other hidden frames");
    setCoordinateFrameState(managed,"user",false,true);
    const auto deletedTree=buildSceneExplorerViewModel(managed,{},{});
    for(const auto& node:deletedTree.nodes)
        require(node.ref.kind!=SceneExplorerNodeKind::UserFrame,"Deleted user frame must not return in the tree");
    session.setDocument(managed,{},false,false);
    require(session.saveToPath(path,true,&error) && loaded.loadFromPath(path,nullptr,&error),"Frame management state must save and reopen");
    require(coordinateFrameDeleted(loaded.document(),"user") && !coordinateFrameVisible(loaded.document(),"world") &&
        !coordinateFrameVisible(loaded.document(),"tcp:gun_attachment"),"Frame deletion and visibility must persist");
    auto library=loaded.document();
    for(const auto& id : {"input-one", "best-two"}) {
        const QJsonObject record{{"library_id",id},{"display_name",id},{"validation_status","incomplete_failed"},
            {"exports",QJsonObject{{"paq","# incomplete_failed\n0 0 0 1 0 0 0 50 0 0 0 0\n"}}}};
        library.extensions.push_back({std::string("rws.trajectory.")+id,1,
            QJsonDocument(record).toJson(QJsonDocument::Compact).toStdString()});
    }
    session.setDocument(library,path,true,false);
    require(session.saveToPath(path,false,&error) && loaded.loadFromPath(path,nullptr,&error),
        "Trajectory history including incomplete exports must survive save/reopen");
    const auto libraryTree=buildSceneExplorerViewModel(loaded.document(),{},{});
    int trajectories=0;
    for(const auto& node:libraryTree.nodes) if(node.ref.kind==SceneExplorerNodeKind::Trajectory) ++trajectories;
    require(trajectories==2,"Trajectory tree must retain both old input and new incomplete versions");

    // The ZS single-tool path must use its existing runtime pose API and must
    // not infer ownership from another object's identical STL resource path.
    auto single = runtimeDoc;
    single.mountedAttachments.erase(std::remove_if(single.mountedAttachments.begin(),
        single.mountedAttachments.end(), [](const auto& a) { return a.id != "gun_attachment"; }),
        single.mountedAttachments.end());
    auto& mounted = single.mountedAttachments.front();
    auto tool = std::find_if(single.attachmentAssets.begin(), single.attachmentAssets.end(),
        [&](const auto& a) { return a.id == mounted.assetId; });
    require(tool != single.attachmentAssets.end(), "Single-tool fixture needs its canonical definition");
    tool->assetMountToVisual.x = .17;
    tool->assetMountToVisual.yaw = .6;
    mounted.mountToAssetMount.x = .3;
    mounted.mountToAssetMount.roll = -.4;
    single.robots.front().baseTransform.x = .5;
    single.robots.front().baseTransform.yaw = .2;
    single.objects[1].objectFrames.push_back({"unrelated_frame", "Independent frame", {}, true});
    require(consumeMountedToolSources(single), "Legacy ZS tool must convert to one entity");
    require(std::none_of(single.objects.begin(), single.objects.end(),
        [](const auto& o) { return o.id == "gun"; }), "Converted tool must not retain a hidden source object");
    ProjectScene singleScene;
    singleScene.setProjectDocument(single, std::filesystem::path(directory.path().toStdWString()));
    require(singleScene.initialize(), "Converted ZS scene must initialize");
    simulation_project::TransformDesc worldVisual, worldTcp, worldLink;
    require(singleScene.mountedAttachmentPoses("gun_attachment", worldVisual, worldTcp) &&
        singleScene.robotLinkTransform("robot", "ee_link", worldLink),
        "Existing ZS runtime API must expose the current installed-tool pose");
    const Eigen::Isometry3d expectedVisual = coordinateTransform(worldLink) *
        coordinateTransform(single.robotMounts.front().linkToMount) *
        coordinateTransform(mounted.mountToAssetMount) * coordinateTransform(tool->assetMountToVisual);
    require(coordinateTransform(worldVisual).matrix().isApprox(expectedVisual.matrix(), 1e-10),
        "Single tool pose must retain robot, mount, instance and visual offsets");
    bool sourceVisible = true;
    require(!singleScene.sceneObjectVisible("gun", sourceVisible) && singleScene.mountedAttachments().size() == 1,
        "Runtime must contain one mounted gun and no standalone source node");
    singleScene.setCoatingAnalysisView(false);
    singleScene.setCoatingModelVisibilities({{"gun", true}});
    require(!singleScene.sceneObjectVisible("gun", sourceVisible),
        "Coating transitions cannot resurrect a source entity that no longer exists");
    auto switchTcp = single;
    auto& definitions = switchTcp.attachmentAssets;
    const auto definition = std::find_if(definitions.begin(),definitions.end(),
        [&](const auto& item){return item.id==mounted.assetId;});
    require(definition!=definitions.end(),"Mounted definition must exist");
    auto& localFrames=definition->functionalFrames;
    auto original = activeTcp(localFrames);
    require(original!=localFrames.end(),"Fixture must have an active TCP");
    const auto spareFrame = *original;
    auto offsetFrame = spareFrame;
    offsetFrame.id += "_test_offset";
    offsetFrame.name = "Test Offset";
    const auto localOffset = tcpWithSprayOffset(tcpTransformMatrix(original->assetMountToFrame),4,200);
    offsetFrame.assetMountToFrame=tcpTransformDesc(localOffset);
    offsetFrame.primary=true;
    original->primary=false;
    localFrames.push_back(offsetFrame);
    const auto offsetTree=buildSceneExplorerViewModel(switchTcp,{},{});
    require(std::count_if(offsetTree.nodes.begin(),offsetTree.nodes.end(),[](const auto& node){
        return node.ref.kind==SceneExplorerNodeKind::ToolTcp && node.text.contains("[hidden]");
    })>=1,"A spare TCP must be hidden by default");
    require(singleScene.applyToolTcpDocument(switchTcp),"TCP change must refresh the existing scene in place");
    require(singleScene.mountedAttachmentPoses("gun_attachment",worldVisual,worldTcp),"In-place TCP must be visible to SDK reads");
    const auto expectedTcp=coordinateTransform(worldLink)*coordinateTransform(single.robotMounts.front().linkToMount)*
        coordinateTransform(mounted.mountToAssetMount)*localOffset;
    require(coordinateTransform(worldTcp).matrix().isApprox(expectedTcp.matrix(),1e-10),
        "In-place switch must update the mounted world TCP and preserve the live mounting transform");
    const auto hiddenNode = std::find_if(offsetTree.nodes.begin(), offsetTree.nodes.end(), [&](const auto& node) {
        return node.ref.kind == SceneExplorerNodeKind::ToolTcp && node.ref.id.toStdString() == definition->id &&
            node.ref.linkName.toStdString() == spareFrame.id && node.text.contains("[hidden]");
    });
    require(hiddenNode != offsetTree.nodes.end(), "The hidden TCP must remain available in the tree");
    const auto selectionIntent = SceneSelectionController::intentFromNode(switchTcp, hiddenNode->ref);
    require(selectionIntent.kind == SceneSelectionIntentKind::SelectToolTcp &&
        selectionIntent.itemId == hiddenNode->ref.id && selectionIntent.linkName == hiddenNode->ref.linkName,
        "A hidden TCP row must route to selection by asset and frame ID");
    require(singleScene.selectedToolTcpPreviewPoses().empty(), "Unselected hidden TCPs must have no temporary marker");
    singleScene.setSelectedToolTcp(selectionIntent.itemId.toStdString(), selectionIntent.linkName.toStdString());
    const auto previewPoses = singleScene.selectedToolTcpPreviewPoses();
    const auto expectedSpareTcp = coordinateTransform(worldLink) * coordinateTransform(single.robotMounts.front().linkToMount) *
        coordinateTransform(mounted.mountToAssetMount) * coordinateTransform(spareFrame.assetMountToFrame);
    require(previewPoses.size() == 1 && previewPoses.front().matrix().isApprox(expectedSpareTcp.matrix(), 1e-10),
        "Selecting the hidden TCP must show only its temporary marker at the mounted world pose");
    require(singleScene.mountedAttachmentPoses("gun_attachment", worldVisual, worldTcp) &&
        coordinateTransform(worldTcp).matrix().isApprox(expectedTcp.matrix(), 1e-10),
        "Temporary selection must preserve the enabled TCP used by the SDK");
    singleScene.setSelectedToolTcp(definition->id, offsetFrame.id);
    require(singleScene.selectedToolTcpPreviewPoses().empty(), "Selecting the already visible TCP must end the spare preview");
    singleScene.setSelectedToolTcp(definition->id, spareFrame.id);
    singleScene.setSelectedToolTcp({}, {});
    require(singleScene.selectedToolTcpPreviewPoses().empty(), "Leaving the TCP selection must clear the temporary marker");
    singleScene.setToolTcpPreview("gun_attachment",tcpTransformDesc(fanuc));
    require(singleScene.mountedAttachmentPoses("gun_attachment",worldVisual,worldTcp) &&
        coordinateTransform(worldTcp).matrix().isApprox(expectedTcp.matrix(),1e-10),
        "Draft preview must not change the live TCP exposed to SDK");
    singleScene.clearToolTcpPreview();
    const auto singleTree = buildSceneExplorerViewModel(single, {}, {});
    for(const auto& node : singleTree.nodes)
        require(!(node.ref.kind == SceneExplorerNodeKind::ObjectFrame &&
            node.parentNodeId.contains("gun_attachment") && node.ref.id == "part"),
            "Mounted tool must not borrow frames from an independent object sharing its STL");
    auto detachedDocument = single;
    auto detached = detachMountedTool(detachedDocument, "gun_attachment", worldVisual);
    require(detached.success, "Converted ZS tool must detach through the single-entity path");
    ProjectScene detachedScene;
    detachedScene.setProjectDocument(detachedDocument, std::filesystem::path(directory.path().toStdWString()));
    require(detachedScene.initialize() && detachedScene.mountedAttachments().empty(),
        "Detached ZS scene must not retain a mounted gun");
    require(detachedScene.sceneObjectVisible(detached.restoredSourceObjectId, sourceVisible) && sourceVisible,
        "Detached gun must become one visible editable scene object");
}
