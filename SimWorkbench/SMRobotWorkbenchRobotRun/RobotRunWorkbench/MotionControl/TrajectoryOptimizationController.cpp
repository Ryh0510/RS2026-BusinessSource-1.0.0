#include "MotionControlModuleController.h"
#include "MotionControlWidget.h"

#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerDocumentController.h"
#include <ProjectMotionPlanning/GaApfCdfPipeline.h>
#include <ProjectMotionPlanning/TrajectoryInverseKinematics.h>
#include <RobotRuntime/RobotRunService.h>
#include <SimulationProject/RuntimePaths.h>
#include <QInputDialog>
#include <QUuid>

namespace robot_qt_viewer
{
    void MotionControlModuleController::optimizeTrajectory()
    {
        const auto source = selectedPlan(m_widget.currentTrajectoryId());
        if(!source) {
            m_widget.setTrajectoryStatus(tr("Select a trajectory to optimize."));
            return;
        }
        const auto names = movableJoints(m_selectedRobotId);
        if(names.size() != 6) {
            m_widget.setTrajectoryStatus(tr("Trajectory optimization requires a six-axis robot."));
            return;
        }
        const auto detector = m_widget.currentCollisionDetectorId();
        if(detector.isEmpty()) {
            m_widget.setTrajectoryStatus(tr("Select a collision detector for trajectory optimization."));
            return;
        }

        motion_planning::ExternalTrajectoryEvaluationRequest request;
        request.plan = *source;
        if(request.plan.trajectory.empty()) {
            request.plan.jointNames.clear();
            for(const auto& joint : names) request.plan.jointNames.push_back(joint.toStdString());
        }
        request.collisionDetectorIds = {detector.toStdString()};
        auto document = m_context.document();
        std::vector<double> seed;
        for(const auto& joint : request.plan.jointNames) {
            double value = 0;
            if(!m_runService.jointValue(request.plan.robotId, joint, value)) return;
            seed.push_back(value);
        }
        std::string error;
        if(!motion_planning::ProjectTrajectoryInverseKinematics::applyJointValuesToRobotInitialJoints(
            document, request.plan.robotId, request.plan.jointNames, seed, &error)) {
            m_widget.setTrajectoryStatus(QString::fromStdString(error));
            return;
        }
        const auto path = m_context.projectSession().path();
        const auto base = path.empty() ? simulation_project::RuntimePaths::applicationRoot() : path.parent_path();
        const auto planId = QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString();
        const auto name = source->name + tr(" (optimized)").toStdString();
        bool accepted = false;
        const double distanceMm = QInputDialog::getDouble(&m_widget, tr("Trajectory Optimization"),
            tr("Nominal spray distance (mm)"), 100.0, 1.0, 1000.0, 1, &accepted);
        if(!accepted || !m_workbenchActive) return;

        if(m_playbackTimer.isActive()) stopTrajectory();
        stopAllAutoMotion();
        beginPreparation([document, base, request = std::move(request), planId, name, distanceMm](
            const auto& cancelled) mutable {
            request.cancelled = [cancelled] { return cancelled->load(); };
            request.ik.cancelled = request.cancelled;
            motion_planning::GaSurfaceSearchOptions surface;
            surface.sprayDistance = distanceMm * .001;
            auto repaired = motion_planning::runGaApfCdfPipeline(document, base, std::move(request), true, surface);
            motion_planning::CartesianIkResult output;
            output.success = repaired.success;
            output.plan = std::move(repaired.plan);
            output.plan.id = planId;
            output.plan.name = name;
            output.diagnostics = std::move(repaired.diagnostics);
            return output;
        }, true);
        m_widget.setTrajectoryStatus(tr("Optimizing trajectory with GA, APF and CDF..."));
    }
}
