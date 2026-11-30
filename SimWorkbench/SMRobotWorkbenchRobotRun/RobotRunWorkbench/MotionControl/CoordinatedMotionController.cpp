#include "MotionControlModuleController.h"
#include "MotionControlWidget.h"

#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerDocumentController.h"
#include "RobotQtViewerViewportPorts.h"
#include "SceneEntityWorkflowController.h"
#include "ViewportReloadWorkflowController.h"
#include <ProjectMotionPlanning/CylinderRasterTemplate.h>
#include <ProjectMotionPlanning/FanucProgramSampling.h>
#include <ProjectMotionPlanning/ProjectMotionPlanning.h>
#include <ProjectMotionPlanning/TrajectoryInverseKinematics.h>
#include <RobotRuntime/RobotRunService.h>
#include <SimulationProject/ProjectDocumentService.h>
#include <SimulationProject/RuntimePaths.h>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QSpinBox>
#include <QUuid>

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <stdexcept>

namespace robot_qt_viewer
{
    namespace
    {
        constexpr const char* cylinderOwner = "robot-run-cylinder-raster";

        smrobot::visualization::TransformMatrix meshTransform(const Eigen::Isometry3d& pose)
        {
            smrobot::visualization::TransformMatrix output;
            const Eigen::Matrix4f matrix = pose.matrix().cast<float>();
            std::copy_n(matrix.data(), 16, output.columnMajor.begin());
            return output;
        }

        smrobot::visualization::CustomMeshDesc cylinderMesh(const motion_planning::CylinderRasterSettings& settings)
        {
            using namespace smrobot::visualization;
            CustomMeshDesc mesh;
            mesh.ownerId = cylinderOwner;
            mesh.meshId = "workpiece";
            mesh.name = "Cylinder workpiece preview";
            mesh.mesh.normalMode = MeshNormalMode::GenerateFlat;
            constexpr int segments = 96;
            constexpr double revolution = 6.283185307179586;
            const float top = static_cast<float>(settings.height + 2.0 * settings.bottom);
            for(int i = 0; i < segments; ++i) {
                const double a = revolution * i / segments;
                const double b = revolution * (i + 1) / segments;
                const auto offset = static_cast<std::uint32_t>(mesh.mesh.positions.size());
                const float ax = static_cast<float>(settings.radius * std::cos(a));
                const float ay = static_cast<float>(settings.radius * std::sin(a));
                const float bx = static_cast<float>(settings.radius * std::cos(b));
                const float by = static_cast<float>(settings.radius * std::sin(b));
                mesh.mesh.positions.insert(mesh.mesh.positions.end(),
                    {{ax, ay, 0}, {bx, by, 0}, {bx, by, top}, {ax, ay, top}, {0, 0, 0}, {0, 0, top}});
                const Color4f color = i < 3 ? Color4f{1.f, .5f, .12f, 1.f} : Color4f{.5f, .58f, .65f, 1.f};
                mesh.mesh.colors.insert(mesh.mesh.colors.end(), 6, color);
                for(const auto index : {0u, 1u, 2u, 0u, 2u, 3u, 4u, 1u, 0u, 5u, 3u, 2u}) {
                    mesh.mesh.indices.push_back(offset + index);
                }
            }
            return mesh;
        }

        smrobot::visualization::CustomMeshDesc rasterMesh(const motion_planning::CylinderRasterPath& raster)
        {
            using namespace smrobot::visualization;
            CustomMeshDesc mesh;
            mesh.ownerId = cylinderOwner;
            mesh.meshId = "raster";
            mesh.name = "Cylinder TCP path preview";
            mesh.appearance.baseColor = {.15f, .9f, .65f, 1.f};
            mesh.appearance.shading = MeshShadingMode::Unlit;
            mesh.mesh.normalMode = MeshNormalMode::GenerateFlat;
            const auto& points = raster.source.cartesianControlPoints.points;
            for(std::size_t i = 1; i < points.size(); ++i) {
                const Eigen::Vector3d a = points[i - 1].tcpPose.translation();
                const Eigen::Vector3d b = points[i].tcpPose.translation();
                if((b - a).squaredNorm() < 1e-18) continue;
                const Eigen::Vector3d direction = (b - a).normalized();
                const Eigen::Vector3d u = direction.unitOrthogonal() * .0007;
                const Eigen::Vector3d v = direction.cross(u);
                const auto offset = static_cast<std::uint32_t>(mesh.mesh.positions.size());
                const Eigen::Vector3d vertices[] = {a + u, a + v, a - u, a - v, b + u, b + v, b - u, b - v};
                for(const auto& point : vertices) {
                    mesh.mesh.positions.push_back({float(point.x()), float(point.y()), float(point.z())});
                }
                for(std::uint32_t k = 0; k < 4; ++k) {
                    const auto next = (k + 1) % 4;
                    for(const auto index : {k, next, k + 4, next, next + 4, k + 4}) {
                        mesh.mesh.indices.push_back(offset + index);
                    }
                }
            }
            return mesh;
        }
    }

    struct MotionControlModuleController::CylinderVisuals
    {
        motion_planning::CoordinatedIkModel model;
        std::vector<smrobot::visualization::CustomMeshHandle> handles;
        Eigen::Isometry3d lastPose = Eigen::Isometry3d::Identity();
    };

    void MotionControlModuleController::clearCylinderVisuals()
    {
        if(!m_cylinderVisuals) return;
        if(auto* view = m_context.visualizationViewport()) view->clearCustomMeshes(cylinderOwner);
        m_cylinderVisuals.reset();
    }

    void MotionControlModuleController::updateCylinderVisuals()
    {
        if(!m_cylinderVisuals) return;
        auto* view = m_context.visualizationViewport();
        if(!view) return;
        const auto& model = m_cylinderVisuals->model;
        auto joints = model.seed;
        for(std::size_t i = 0; i < joints.size(); ++i) {
            if(!m_runService.jointValue(model.robotId, model.jointNames[i], joints[i])) return;
        }
        const auto pose = model.forward(joints).worldWorkpiece;
        if(pose.matrix().isApprox(m_cylinderVisuals->lastPose.matrix(), 1e-10)) return;
        for(const auto& handle : m_cylinderVisuals->handles) {
            if(!view->setCustomMeshTransform(handle, meshTransform(pose)).success) {
                clearCylinderVisuals();
                return;
            }
        }
        m_cylinderVisuals->lastPose = pose;
    }

    void MotionControlModuleController::addCoordinatedExample()
    {
        if(!m_workbenchActive) return;
        const auto model = simulation_project::RuntimePaths::applicationRoot()
            / "data" / "robot" / "franka_panda_turntable" / "panda_with_turntable_stl.urdf";
        if(!std::filesystem::is_regular_file(model)) {
            m_widget.setTrajectoryStatus(tr("The Panda and turntable example asset is unavailable."));
            return;
        }
        stopTrajectory();
        stopAllAutoMotion();
        SceneEntityWorkflowController workflow(m_context);
        const auto imported = workflow.importRobotFromPath(model, "urdf");
        if(!imported.success) {
            m_widget.setTrajectoryStatus(imported.message);
            return;
        }
        const auto home = m_context.documentController().mutateProject(
            QStringLiteral("robotRunCoordinatedHome"), ProjectDirtyPolicy::UserEdit,
            [&imported](simulation_project::ProjectDocumentService& service, bool& changed, std::string& error) {
                auto* robot = service.findRobot(imported.entityId.toStdString());
                if(!robot) {
                    error = "Imported robot is unavailable.";
                    return false;
                }
                robot->initialJoints = {{"panda_joint1", .1}, {"panda_joint2", -.45}, {"panda_joint3", .1},
                    {"panda_joint4", -1.6}, {"panda_joint5", .1}, {"panda_joint6", 1.35}, {"panda_joint7", .4},
                    {"turntable_joint", 0}};
                changed = true;
                return true;
            });
        ViewportReloadWorkflowController reload(m_context);
        const auto loaded = home.success ? reload.reload(QStringLiteral("robotRunCoordinatedExample")) : ViewportReloadWorkflowResult{};
        if(!loaded.success) {
            workflow.restoreImportState(imported);
            reload.reload(QStringLiteral("robotRunCoordinatedExampleRollback"));
            m_widget.setTrajectoryStatus(home.success ? loaded.errorMessage : home.message);
            return;
        }
        selectRobot(imported.entityId);
        m_widget.setTrajectoryStatus(tr("Panda and turntable example added."));
    }

    void MotionControlModuleController::prepareCylinderRaster()
    {
        if(m_selectedRobotId.isEmpty()) {
            m_widget.setTrajectoryStatus(tr("Select the Panda and turntable robot."));
            return;
        }
        QDialog dialog(&m_widget);
        dialog.setWindowTitle(tr("Cylinder Raster"));
        QFormLayout form(&dialog);
        motion_planning::CylinderRasterSettings settings;
        const auto field = [&](const QString& label, double value, double minimum, double maximum) {
            auto* input = new QDoubleSpinBox(&dialog);
            input->setRange(minimum, maximum);
            input->setDecimals(2);
            input->setValue(value * 1000.0);
            form.addRow(label, input);
            return input;
        };
        auto* radius = field(tr("Radius (mm)"), settings.radius, 1, 1000);
        auto* height = field(tr("Scan height (mm)"), settings.height, 1, 2000);
        auto* bottom = field(tr("Start height (mm)"), settings.bottom, 0, 2000);
        auto* clearance = field(tr("TCP clearance (mm)"), settings.clearance, 1, 1000);
        auto* speed = field(tr("Scan speed (mm/s)"), settings.speed, 1, 1000);
        QSpinBox columns(&dialog);
        columns.setRange(3, 180);
        columns.setValue(settings.columns);
        form.addRow(tr("Columns"), &columns);
        QDialogButtonBox buttons(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
        form.addRow(&buttons);
        connect(&buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
        connect(&buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
        const QString robot = m_selectedRobotId;
        if(dialog.exec() != QDialog::Accepted || !m_workbenchActive || robot != m_selectedRobotId) return;
        settings.radius = radius->value() * .001;
        settings.height = height->value() * .001;
        settings.bottom = bottom->value() * .001;
        settings.clearance = clearance->value() * .001;
        settings.speed = speed->value() * .001;
        settings.columns = columns.value();
        if(m_playbackTimer.isActive()) stopTrajectory();
        stopAllAutoMotion();
        clearCylinderVisuals();
        motion_planning::StoredMotionPlan source;
        source.id = QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString();
        source.robotId = m_selectedRobotId.toStdString();
        prepareCoordinatedTrajectory(std::move(source), &settings);
    }

    void MotionControlModuleController::prepareCoordinatedTrajectory(motion_planning::StoredMotionPlan plan,
        const motion_planning::CylinderRasterSettings* cylinder)
    {
        const auto path = m_context.projectSession().path();
        const auto base = path.empty() ? simulation_project::RuntimePaths::applicationRoot() : path.parent_path();
        const auto document = m_context.document();
        const bool checkCollision = m_widget.collisionMonitoringChecked();
        const auto detector = m_widget.currentCollisionDetectorId().toStdString();
        const auto names = movableJoints(m_selectedRobotId);
        std::map<std::string, double> live;
        for(const auto& name : names) {
            double value;
            if(m_runService.jointValue(plan.robotId, name.toStdString(), value)) {
                live.emplace(name.toStdString(), value);
            }
        }
        const auto settings = cylinder ? std::optional<motion_planning::CylinderRasterSettings>(*cylinder) : std::nullopt;
        struct Preview
        {
            motion_planning::CoordinatedIkModel model;
            motion_planning::CylinderRasterPath raster;
        };
        const auto preview = std::make_shared<Preview>();
        const int frameRate = m_widget.trajectoryFrameRate();
        const bool blendCnt = m_widget.blendFanucCorners();
        beginPreparation([plan = std::move(plan), document, base, live, checkCollision, detector, settings, preview, frameRate, blendCnt](
            const auto& cancelled) mutable {
            std::string error;
            auto model = motion_planning::ProjectCoordinatedKinematics::create(
                document, base, plan.robotId, "", "", error);
            if(!model.forward) throw std::runtime_error(error);
            for(std::size_t j = 0; j < model.jointNames.size(); ++j) {
                const auto it = live.find(model.jointNames[j]);
                if(it != live.end()) model.seed[j] = it->second;
            }
            motion_planning::CoordinatedIkOptions options;
            options.targetFrame = motion_planning::CoordinatedTargetFrame::World;
            if(settings) {
                auto raster = motion_planning::makeCylinderRaster(model, *settings);
                preview->raster = raster;
                raster.source.id = plan.id;
                plan = std::move(raster.source);
                options = std::move(raster.options);
            }
            options.useGpu = qgetenv("RWS_PROGRAM_DEMO_IK") != "cpu";
            options.cancelled = [cancelled] { return cancelled->load(); };
            if(!settings) {
                plan.cartesianControlPoints = motion_planning::sampleFanucProgram(
                    plan, frameRate, blendCnt, options.cancelled);
            }
            if(checkCollision && !detector.empty()) {
                motion_planning::ProjectPlanningRequest request;
                request.robotId = model.robotId;
                request.jointNames = model.jointNames;
                request.start = request.goal = model.seed;
                request.collisionDetectorIds = {detector};
                std::shared_ptr<motion_planning::ProjectPlanningSceneSnapshot> scene =
                    motion_planning::ProjectPlanningSceneBuilder::build(document, base, request, &error);
                if(!scene) throw std::runtime_error(error);
                options.validateState = [scene](const auto& joints) { return scene->validateState(joints); };
                options.validateMotion = [scene, cancelled](const auto& from, const auto& to) {
                    motion_planning::MotionValidationOptions checks;
                    checks.preserveJointTurns = true;
                    checks.maxJointStep = .01;
                    checks.cancelled = [cancelled] { return cancelled->load(); };
                    return scene->validateMotion(from, to, checks);
                };
            }
            auto coordinated = motion_planning::CoordinatedTrajectoryInverseKinematics::solve(plan, model, options);
            motion_planning::CartesianIkResult output;
            output.success = coordinated.success;
            if(output.success && settings) preview->model = std::move(model);
            output.plan = std::move(coordinated.plan);
            if(output.success && !settings) output.plan.id = plan.id;
            output.diagnostics = std::move(coordinated.diagnostics);
            if(!output.success && output.diagnostics.empty()) {
                output.diagnostics.push_back({"coordinated_ik", coordinated.message});
            }
            return output;
        }, settings.has_value(), settings ? std::function<void(const motion_planning::StoredMotionPlan&)>(
            [this, preview](const auto&) {
                auto* view = m_context.visualizationViewport();
                if(!view) return;
                auto visuals = std::make_shared<CylinderVisuals>();
                visuals->model = std::move(preview->model);
                visuals->lastPose = visuals->model.forward(visuals->model.seed).worldWorkpiece;
                for(auto mesh : {cylinderMesh(preview->raster.settings), rasterMesh(preview->raster)}) {
                    mesh.transform = meshTransform(visuals->lastPose);
                    smrobot::visualization::CustomMeshHandle handle;
                    if(!view->upsertCustomMesh(mesh, handle).success) {
                        view->clearCustomMeshes(cylinderOwner);
                        m_widget.setTrajectoryStatus(tr("Cylinder trajectory ready. Preview could not be displayed."));
                        return;
                    }
                    visuals->handles.push_back(handle);
                }
                m_cylinderVisuals = std::move(visuals);
            }) : std::function<void(const motion_planning::StoredMotionPlan&)>{});
    }
}
