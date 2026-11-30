#include "MotionControlModuleController.h"
#include "MotionControlWidget.h"

#include "RobotQtViewerDocumentContext.h"
#include "RobotQtViewerDocumentController.h"
#include "RobotQtViewerViewportPorts.h"
#include "UserCoordinateFrame.h"
#include "ViewportReloadWorkflowController.h"
#include <SimulationProject/ProjectDocumentService.h>
#include <SimulationProject/RuntimePaths.h>
#include <ProjectMotionPlanning/FanucProgramSampling.h>
#include <ProjectMotionPlanning/PlacementSearch.h>
#include <ProjectMotionPlanning/ProjectMotionPlanning.h>
#include <ProjectMotionPlanning/TrajectoryInverseKinematics.h>
#include <RobotRuntime/RobotRunService.h>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>
#include <QtMath>
#include <QUuid>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robot_qt_viewer
{
    void MotionControlModuleController::findTrajectoryPlacement()
    {
        const auto source = selectedPlan(m_widget.currentTrajectoryId());
        auto* view = m_context.motionPlanningViewport();
        const auto names = movableJoints(m_selectedRobotId);
        if(!source || !view || source->cartesianControlPoints.empty() || names.size() != 6) {
            m_widget.setTrajectoryStatus(tr("Placement search requires a Cartesian trajectory and a six-axis robot."));
            return;
        }
        const auto document = m_context.document();
        const auto startRevision = m_context.documentController().revision();
        const auto basePath = m_context.projectSession().path();
        const auto base = basePath.empty() ? simulation_project::RuntimePaths::applicationRoot() : basePath.parent_path();
        motion_planning::CartesianIkOptions ik;
        ik.robotId = source->robotId;
        for(const auto& name : names) {
            double value = 0.0;
            if(!m_runService.jointValue(ik.robotId, name.toStdString(), value)) {
                m_widget.setTrajectoryStatus(tr("Current joint values are unavailable."));
                return;
            }
            ik.jointNames.push_back(name.toStdString());
            ik.seedJoints.push_back(value);
        }
        const auto fk = view->robotForwardKinematics(m_selectedRobotId, ik.jointNames, true);
        std::string error;
        if(!fk || !motion_planning::ProjectTrajectoryInverseKinematics::readRevoluteJointLimits(
            document, base, ik.robotId, ik.jointNames, ik.lower, ik.upper, error)) {
            m_widget.setTrajectoryStatus(error.empty() ? tr("TCP kinematics are unavailable.") : QString::fromStdString(error));
            return;
        }

        motion_planning::PlacementSearchOptions search;
        try {
            search.reference = coordinateTransform(userCoordinateFrame(document));
        } catch(const std::exception& exception) {
            m_widget.setTrajectoryStatus(QString::fromUtf8(exception.what()));
            return;
        }
        const auto detector = m_widget.collisionMonitoringChecked() ? m_widget.currentCollisionDetectorId() : QString();
        if(m_playbackTimer.isActive()) stopTrajectory();
        stopAllAutoMotion();
        struct VerifiedPlacement
        {
            motion_planning::PlacementCandidate ranking;
            motion_planning::StoredMotionPlan plan;
        };
        const auto candidates = std::make_shared<std::vector<VerifiedPlacement>>();
        beginPreparation([source = *source, document, base, ik, fk, search, detector, candidates](
            const auto& cancelled) mutable {
            using namespace motion_planning;
            const auto wasCancelled = [cancelled] { return cancelled->load(); };
            ik.worldForwardKinematics = [fk, wasCancelled](const std::vector<double>& q) {
                if(wasCancelled()) throw std::runtime_error("Placement search cancelled.");
                return fk(q);
            };
            const auto referenceInverse = search.reference.inverse();
            std::vector<std::pair<Eigen::Isometry3d, StoredMotionPlan>> checkedPlans;
            const auto evaluate = [&](const Eigen::Isometry3d& frame, PlacementCheck stage) {
                auto candidate = source;
                candidate.trajectory.points.clear();
                auto& points = candidate.cartesianControlPoints.points;
                const auto delta = frame * referenceInverse;
                for(auto& point : points) point.tcpPose = delta * point.tcpPose;
                if(stage == PlacementCheck::Representative && points.size() > 5) {
                    const auto full = points;
                    points.clear();
                    for(std::size_t i = 0; i < 5; ++i) points.push_back(full[i * (full.size() - 1) / 4]);
                }
                if(stage == PlacementCheck::FullPath) {
                    const auto dense = sampleFanucProgram(candidate, 30, false);
                    if(dense.points.size() > points.size()) {
                        points = dense.points;
                    } else {
                        std::vector<robottrajectory::TimedCartesianPoint> samples{points.front()};
                        for(std::size_t edge = 1; edge < points.size(); ++edge) {
                            const auto& a = points[edge - 1];
                            const auto& b = points[edge];
                            const double length = (b.tcpPose.translation() - a.tcpPose.translation()).norm();
                            const double angle = Eigen::Quaterniond(a.tcpPose.linear()).angularDistance(
                                Eigen::Quaterniond(b.tcpPose.linear()));
                            const int count = static_cast<int>(std::max({1.0, std::ceil(length / .01), std::ceil(angle / .02)}));
                            if(samples.size() + count > 100000) throw std::runtime_error("Placement path sample budget exceeded.");
                            for(int i = 1; i <= count; ++i) {
                                auto point = b;
                                const double t = double(i) / count;
                                point.time = a.time + t * (b.time - a.time);
                                point.tcpPose.translation() = (1 - t) * a.tcpPose.translation() + t * b.tcpPose.translation();
                                point.tcpPose.linear() = Eigen::Quaterniond(a.tcpPose.linear()).slerp(
                                    t, Eigen::Quaterniond(b.tcpPose.linear())).toRotationMatrix();
                                samples.push_back(point);
                            }
                        }
                        points = std::move(samples);
                    }
                }
                const auto solved = ProjectTrajectoryInverseKinematics::solveCartesianControlPoints(document, candidate, ik);
                PlacementEvaluation rating;
                rating.coverage = double(solved.solvedPointCount()) / points.size();
                rating.fullPath = stage == PlacementCheck::FullPath && solved.success;
                rating.minimumLimitMargin = 1.0;
                const auto& joints = solved.plan.trajectory.points;
                for(std::size_t i = 0; i < joints.size(); ++i) {
                    for(std::size_t j = 0; j < ik.jointNames.size(); ++j) {
                        const double q = joints[i].q[j];
                        if(i) rating.maxJointStep = std::max(rating.maxJointStep, std::abs(q - joints[i - 1].q[j]));
                        const double width = ik.upper[j] - ik.lower[j];
                        if(std::isfinite(width) && width > 0) rating.minimumLimitMargin = std::min(
                            rating.minimumLimitMargin, std::min(q - ik.lower[j], ik.upper[j] - q) / width);
                    }
                }
                if(rating.fullPath && !detector.isEmpty()) {
                    auto placedDocument = document;
                    changeUserCoordinateFrame(placedDocument, coordinatePose(frame));
                    ProjectPlanningRequest request;
                    request.robotId = ik.robotId;
                    request.jointNames = ik.jointNames;
                    request.collisionDetectorIds = {detector.toStdString()};
                    std::string message;
                    auto scene = ProjectPlanningSceneBuilder::build(placedDocument, base, request, &message);
                    rating.fullPath = scene != nullptr;
                    if(scene) {
                        MotionValidationOptions validation;
                        validation.maxJointStep = .01;
                        validation.preserveJointTurns = true;
                        validation.cancelled = wasCancelled;
                        for(std::size_t i = 0; i < joints.size() && rating.fullPath; ++i) {
                            const auto valid = i ? scene->validateMotion(joints[i - 1].q, joints[i].q, validation) :
                                scene->validateState(joints[i].q);
                            rating.fullPath = valid.valid;
                            if(!valid.valid) rating.detail = valid.message;
                        }
                        rating.collisionChecked = rating.fullPath;
                    } else {
                        rating.detail = message;
                    }
                }
                if(rating.fullPath) {
                    auto result = solved.plan;
                    result.cartesianControlPoints = source.cartesianControlPoints;
                    for(auto& point : result.cartesianControlPoints.points) point.tcpPose = delta * point.tcpPose;
                    checkedPlans.emplace_back(frame, std::move(result));
                }
                return rating;
            };
            const auto placements = PlacementSearch::run(search, evaluate, wasCancelled);
            CartesianIkResult result;
            if(placements.candidates.empty()) {
                result.diagnostics.push_back({"placement_search", placements.message});
                return result;
            }
            for(const auto& candidate : placements.candidates) {
                const auto found = std::find_if(checkedPlans.begin(), checkedPlans.end(),
                    [&](const auto& checked) { return checked.first.matrix().isApprox(candidate.frame.matrix()); });
                if(found != checkedPlans.end()) {
                    candidates->push_back({candidate, std::move(found->second)});
                }
            }
            if(candidates->empty()) throw std::runtime_error("No verified placement plan is available.");
            result.success = true;
            return result;
        }, false, [this, candidates, startRevision](const motion_planning::StoredMotionPlan&) {
            const auto snapshotMatches = [&] {
                const auto& source = candidates->front().plan;
                return startRevision == m_context.documentController().revision() && m_workbenchActive &&
                    source.robotId == m_selectedRobotId.toStdString() &&
                    source.id == m_widget.currentTrajectoryId().toStdString();
            };
            const auto stale = tr("The project, robot or selected trajectory changed. Run the search again.");
            if(!snapshotMatches()) {
                m_widget.setTrajectoryStatus(stale);
                return;
            }

            QDialog dialog(&m_widget);
            dialog.setWindowTitle(tr("Trajectory Placement"));
            auto* layout = new QVBoxLayout(&dialog);
            layout->addWidget(new QLabel(tr("Select a verified placement to preview its TCP path."), &dialog));
            auto* rows = new QComboBox(&dialog);
            rows->setAccessibleName(tr("Verified placements"));
            auto* detail = new QLabel(&dialog);
            for(const auto& candidate : *candidates) {
                const auto frame = candidate.ranking.frame.translation() * 1000.;
                rows->addItem(tr("X %1   Y %2   Z %3 mm")
                    .arg(frame.x(), 0, 'f', 1).arg(frame.y(), 0, 'f', 1).arg(frame.z(), 0, 'f', 1));
            }
            layout->addWidget(rows);
            layout->addWidget(detail);
            auto* buttons = new QDialogButtonBox(QDialogButtonBox::Apply | QDialogButtonBox::Cancel, &dialog);
            layout->addWidget(buttons);
            connect(buttons->button(QDialogButtonBox::Apply), &QPushButton::clicked, &dialog, &QDialog::accept);
            connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
            const QString overlayId = QStringLiteral("robotRunPlacementCandidate");
            const auto& initialDocument = m_context.document();
            const auto userFromWorld = coordinateTransform(userCoordinateFrame(initialDocument)).inverse();
            std::vector<std::string> previewedObjects;
            for(const auto& object : initialDocument.objects) {
                if(belongsToUserFrame(initialDocument, object)) previewedObjects.push_back(object.id);
            }
            const auto previewWorkpieces = [&](const Eigen::Isometry3d& delta) {
                if(auto* view = m_context.assemblyViewport()) {
                    for(const auto& object : m_context.document().objects) {
                        if(std::find(previewedObjects.begin(), previewedObjects.end(), object.id) != previewedObjects.end()) {
                            view->previewSceneObjectTransform(QString::fromStdString(object.id),
                                coordinatePose(delta * coordinateTransform(object.transform)));
                        }
                    }
                }
            };
            const auto preview = [&](int row) {
                if(row < 0 || !snapshotMatches()) return;
                const auto& candidate = (*candidates)[static_cast<std::size_t>(row)];
                const auto frame = coordinatePose(candidate.ranking.frame);
                previewWorkpieces(candidate.ranking.frame * userFromWorld);
                detail->setText(tr("%1   Roll %2   Pitch %3   Yaw %4 deg")
                    .arg(candidate.ranking.evaluation.collisionChecked ?
                        tr("Kinematics and collision checked.") : tr("Kinematics checked."))
                    .arg(qRadiansToDegrees(frame.roll), 0, 'f', 1)
                    .arg(qRadiansToDegrees(frame.pitch), 0, 'f', 1)
                    .arg(qRadiansToDegrees(frame.yaw), 0, 'f', 1));
                if(auto* view = m_context.motionPlanningViewport()) {
                    std::vector<simulation_project::TransformDesc> points;
                    points.reserve(candidate.plan.cartesianControlPoints.points.size());
                    for(const auto& point : candidate.plan.cartesianControlPoints.points) {
                        points.push_back(coordinatePose(point.tcpPose));
                    }
                    view->setTrajectoryControlPointOverlay(overlayId, points, true, false);
                    view->setTrajectoryControlPointLineVisible(true);
                }
            };
            connect(rows, QOverload<int>::of(&QComboBox::currentIndexChanged), &dialog, preview);
            preview(rows->currentIndex());
            const auto accepted = dialog.exec() == QDialog::Accepted;
            previewWorkpieces(Eigen::Isometry3d::Identity());
            if(auto* view = m_context.motionPlanningViewport()) view->clearTrajectoryControlPointOverlay(overlayId);
            if(m_workbenchActive) updateTrajectoryPreview();
            if(!snapshotMatches()) {
                m_widget.setTrajectoryStatus(stale);
                return;
            }
            if(!accepted || rows->currentIndex() < 0) {
                m_widget.setTrajectoryStatus(tr("Placement selection cancelled."));
                return;
            }
            auto& selection = (*candidates)[static_cast<std::size_t>(rows->currentIndex())];
            const auto chosen = coordinatePose(selection.ranking.frame);
            const auto previous = m_context.document();
            const bool dirty = m_context.projectSession().isDirty();
            auto placed = std::move(selection.plan);
            placed.id = QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString();
            placed.name += tr(" (placed)").toStdString();
            const auto mutation = m_context.documentController().mutateProject(
                QStringLiteral("robotRunPlacement"), ProjectDirtyPolicy::UserEdit,
                [&](simulation_project::ProjectDocumentService& service, bool& changed, std::string& error) {
                    changeUserCoordinateFrame(service.document(), chosen);
                    changed = motion_planning::MotionPlanningProjectStore::upsertPlan(service.document(), placed, &error);
                    return changed;
                });
            if(!mutation.success) {
                m_widget.setTrajectoryStatus(mutation.message);
                return;
            }
            ViewportReloadWorkflowController reload(m_context);
            const auto loaded = reload.reload(QStringLiteral("robotRunPlacement"));
            if(!loaded.success) {
                m_context.documentController().restoreProjectSnapshot(QStringLiteral("robotRunPlacementRollback"), previous, dirty);
                reload.reload(QStringLiteral("robotRunPlacementRollback"));
                m_widget.setTrajectoryStatus(loaded.errorMessage);
                return;
            }
            refreshTrajectories();
            m_widget.selectTrajectory(QString::fromStdString(placed.id));
            loadJointTrajectory(placed);
        });
        m_widget.setTrajectoryStatus(tr("Searching and validating trajectory placements..."));
    }
}
