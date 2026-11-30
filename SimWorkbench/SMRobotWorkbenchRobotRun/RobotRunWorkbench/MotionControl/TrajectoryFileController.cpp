#include "MotionControlModuleController.h"
#include "MotionControlWidget.h"

#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerDocumentController.h"
#include "RobotQtViewerViewportPorts.h"
#include "UserCoordinateFrame.h"
#include <ProjectMotionPlanning/TrajectoryImport.h>
#include <ProjectMotionPlanning/FanucTrajectoryExport.h>
#include <ProjectMotionPlanning/RapidTrajectoryExport.h>
#include <SimulationProject/ProjectDocumentService.h>
#include <QDialogButtonBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QSaveFile>
#include <QSpinBox>
#include <QTextStream>
#include <QUuid>

#include <algorithm>

namespace robot_qt_viewer
{
    void MotionControlModuleController::setFreeformPlanProvider(FreeformPlanProvider provider)
    {
        m_freeformPlanProvider = std::move(provider);
    }

    void MotionControlModuleController::selectFreeformTrajectory()
    {
        if(!m_selectedRobotId.isEmpty()) importFreeformTrajectory(false);
    }

    void MotionControlModuleController::importFreeformTrajectory(bool prepare)
    {
        if(!m_workbenchActive || m_selectedRobotId.isEmpty() || !m_freeformPlanProvider) {
            m_widget.setTrajectoryStatus(tr("Select a robot and generate a curve plan first."));
            return;
        }
        std::vector<std::string> names;
        for(const auto& name : movableJoints(m_selectedRobotId)) names.push_back(name.toStdString());
        motion_planning::StoredMotionPlan plan;
        QString error;
        if(!m_freeformPlanProvider(m_selectedRobotId, names, plan, error)) {
            m_widget.setTrajectoryStatus(error);
            return;
        }
        const QString id = QString::fromStdString(plan.id);
        if(!selectedPlan(id)) {
            const auto change = m_context.documentController().mutateProject(
                QStringLiteral("robotRunImportFreeform"), ProjectDirtyPolicy::UserEdit,
                [&plan](simulation_project::ProjectDocumentService& service, bool& changed, std::string& error) {
                    changed = motion_planning::MotionPlanningProjectStore::upsertPlan(service.document(), plan, &error);
                    return changed;
                });
            if(!change.success) {
                m_widget.setTrajectoryStatus(change.message);
                return;
            }
        }
        refreshTrajectories();
        m_widget.selectTrajectory(id);
        if(prepare) loadTrajectory(id);
    }

    void MotionControlModuleController::importTrajectoryFile()
    {
        if(m_selectedRobotId.isEmpty()) return;
        const QString robotId = m_selectedRobotId;
        const QString filename = QFileDialog::getOpenFileName(&m_widget, tr("Import Trajectory"), {},
            tr("Trajectory Files (*.csv *.txt *.json *.kf *.ls *.LS *.mod *.MOD)"));
        if(filename.isEmpty() || !m_workbenchActive || robotId != m_selectedRobotId) return;

        motion_planning::TrajectoryImportOptions options;
        options.robotId = robotId.toStdString();
        options.allowFanucCartesianEntry = true;
        options.resolveCandidateFrame = [this](const std::string& frame, const std::string& workpieceId)
            -> std::optional<Eigen::Isometry3d> {
            const auto& document = m_context.document();
            if(!workpieceId.empty() && (frame == "user" || frame == "workpiece")) {
                const auto object = std::find_if(document.objects.begin(), document.objects.end(),
                    [&](const auto& entry) { return entry.id == workpieceId; });
                if(object != document.objects.end()) return coordinateTransform(object->transform);
                return std::nullopt;
            }
            if(frame == "user") return coordinateTransform(userCoordinateFrame(document));
            return std::nullopt;
        };
        for(const auto& joint : movableJoints(robotId)) {
            options.jointNames.push_back(joint.toStdString());
        }
        options.planId = QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString();
        options.planName = QFileInfo(filename).completeBaseName().toStdString();
        const auto result = motion_planning::ProjectTrajectoryImporter::importFile(
            std::filesystem::u8path(filename.toUtf8().constData()), options);
        if(!result.success) {
            m_widget.setTrajectoryStatus(QString::fromStdString(result.message()));
            return;
        }

        const auto mutation = m_context.documentController().mutateProject(
            QStringLiteral("robotRunTrajectoryImport"), ProjectDirtyPolicy::UserEdit,
            [&result](simulation_project::ProjectDocumentService& service, bool& changed, std::string& error) {
                changed = motion_planning::MotionPlanningProjectStore::upsertPlan(service.document(), result.plan, &error);
                return changed;
            });
        if(!mutation.success) {
            m_widget.setTrajectoryStatus(mutation.message);
            return;
        }
        refreshTrajectories();
        m_widget.selectTrajectory(QString::fromStdString(result.plan.id));
        m_widget.setTrajectoryStatus(QString::fromStdString(result.message()));
        if(result.dataKind != motion_planning::TrajectoryImportDataKind::CandidateArchive) {
            loadTrajectory(QString::fromStdString(result.plan.id));
        }
    }

    void MotionControlModuleController::exportTrajectoryFile()
    {
        const auto plan = selectedPlan(m_widget.currentTrajectoryId());
        if(!plan) return;

        const QString textFilter = tr("Pose Matrix Text (*.txt)");
        const QString fanucFilter = tr("FANUC Program (*.ls)");
        const QString abbFilter = tr("ABB Program (*.mod)");
        QFileDialog dialog(&m_widget, tr("Export Trajectory"));
        dialog.setAcceptMode(QFileDialog::AcceptSave);
        dialog.setNameFilters({textFilter, fanucFilter, abbFilter});
        dialog.setDefaultSuffix(QStringLiteral("txt"));
        connect(&dialog, &QFileDialog::filterSelected, &dialog, [&](const QString& selected) {
            dialog.setDefaultSuffix(selected == fanucFilter ? QStringLiteral("ls") :
                selected == abbFilter ? QStringLiteral("mod") : QStringLiteral("txt"));
        });
        if(dialog.exec() != QDialog::Accepted || dialog.selectedFiles().isEmpty()) return;
        const QString path = dialog.selectedFiles().front();
        const QString filter = dialog.selectedNameFilter();

        auto exportPlan = *plan;
        if(exportPlan.cartesianControlPoints.empty()) {
            auto* view = m_context.motionPlanningViewport();
            const auto fk = view ? view->robotForwardKinematics(
                QString::fromStdString(plan->robotId), plan->jointNames, true) :
                IRobotQtViewerMotionPlanningViewportPort::RobotForwardKinematics{};
            if(!fk) {
                m_widget.setTrajectoryStatus(tr("TCP kinematics are unavailable for this trajectory."));
                return;
            }
            for(const auto& point : plan->trajectory.points) {
                robottrajectory::TimedCartesianPoint tcp;
                tcp.time = point.time;
                try {
                    tcp.tcpPose = fk(point.q);
                } catch(const std::exception& error) {
                    m_widget.setTrajectoryStatus(QString::fromUtf8(error.what()));
                    return;
                }
                if(!tcp.tcpPose.matrix().allFinite()) {
                    m_widget.setTrajectoryStatus(tr("The trajectory contains an invalid TCP pose."));
                    return;
                }
                exportPlan.cartesianControlPoints.points.push_back(tcp);
            }
        }

        QByteArray data;
        if(filter == fanucFilter) {
            QDialog cntDialog(&m_widget);
            cntDialog.setWindowTitle(tr("FANUC Export Settings"));
            QFormLayout layout(&cntDialog);
            QSpinBox middleCnt(&cntDialog), endpointCnt(&cntDialog);
            for(auto* input : {&middleCnt, &endpointCnt}) input->setRange(0, 100);
            middleCnt.setValue(100);
            endpointCnt.setValue(0);
            layout.addRow(tr("Intermediate CNT"), &middleCnt);
            layout.addRow(tr("Endpoint CNT"), &endpointCnt);
            QDialogButtonBox buttons(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &cntDialog);
            layout.addRow(&buttons);
            connect(&buttons, &QDialogButtonBox::accepted, &cntDialog, &QDialog::accept);
            connect(&buttons, &QDialogButtonBox::rejected, &cntDialog, &QDialog::reject);
            if(cntDialog.exec() != QDialog::Accepted) return;

            motion_planning::FanucTrajectoryExportOptions options;
            options.preserveCartesianSpeed = true;
            options.pointCnt.assign(exportPlan.cartesianControlPoints.points.size(), middleCnt.value());
            options.pointCnt.front() = endpointCnt.value();
            options.pointCnt.back() = endpointCnt.value();
            const auto result = motion_planning::ProjectFanucTrajectoryExporter::generateCartesian(exportPlan, options);
            if(!result.success) {
                m_widget.setTrajectoryStatus(QString::fromStdString(result.error));
                return;
            }
            data = QByteArray::fromStdString(result.program);
        } else if(filter == abbFilter) {
            const auto result = motion_planning::ProjectRapidTrajectoryExporter::generateCartesian(exportPlan);
            if(!result.success) {
                m_widget.setTrajectoryStatus(QString::fromStdString(result.error));
                return;
            }
            data = QByteArray::fromStdString(result.program);
        } else {
            QTextStream output(&data, QIODevice::WriteOnly);
            output.setRealNumberNotation(QTextStream::FixedNotation);
            output.setRealNumberPrecision(9);
            for(const auto& point : exportPlan.cartesianControlPoints.points) {
                Eigen::Matrix4d matrix = point.tcpPose.matrix();
                matrix.block<3,1>(0,3) *= 1000.0;
                for(int row = 0; row < 4; ++row) {
                    for(int col = 0; col < 4; ++col) {
                        if(col) output << ", ";
                        output << matrix(row, col);
                    }
                    output << '\n';
                }
                output << point.time << "\n\n";
            }
            output.flush();
        }

        QSaveFile file(path);
        if(!file.open(QIODevice::WriteOnly) || file.write(data) != data.size() || !file.commit()) {
            m_widget.setTrajectoryStatus(file.errorString());
            return;
        }
        m_widget.setTrajectoryStatus(tr("Trajectory exported to %1").arg(path));
    }
}
