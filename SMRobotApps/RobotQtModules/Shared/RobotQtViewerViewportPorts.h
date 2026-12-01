#pragma once

#include <filesystem>
#include <functional>
#include <Eigen/Geometry>
#include <vector>

#include <QString>
#include <QHash>
#include <AssetCore/ModelDesc.h>
#include <QStringList>
#include <QJsonObject>
#include <QJsonArray>

#include <SimulationProject/ProjectDocument.h>
#include <VisualizationSDK/CustomMesh.h>
#include <VisualizationSDK/SurfaceScalarOverlay.h>

#include "CollisionRuntimeViewModel.h"
#include "RobotQtViewerEvents.h"

class QWidget;

namespace robot_qt_viewer
{
    struct SprayMeasurementResult
    {
        bool valid = false;
        double distanceMeters = 0.0;
        double angleDegrees = 0.0;
        QString errorMessage;
        // World-space snapshot, retained even when the ray misses the target.
        bool poseValid = false;
        Eigen::Vector3d tcpPosition = Eigen::Vector3d::Zero();
        Eigen::Vector3d sprayDirection = Eigen::Vector3d::UnitZ();
        Eigen::Vector3d hitPosition = Eigen::Vector3d::Zero();
        Eigen::Vector3d surfaceNormal = Eigen::Vector3d::Zero();
        // Complete TCP orientation is needed to display a tool at pose-only samples.
        bool tcpPoseAvailable = false;
        Eigen::Isometry3d tcpPose = Eigen::Isometry3d::Identity();
    };

    struct SprayInspectionView
    {
        QWidget* widget = nullptr;
        std::function<void(const SprayMeasurementResult&, const std::vector<double>&)> select;
        std::function<void()> focus;
    };

    // Transient planning visualization and access to the actual model/TCP.
    // Trajectory and optimization state remain in the planning domain.
    class IRobotQtViewerMotionPlanningViewportPort
    {
    public:
        virtual ~IRobotQtViewerMotionPlanningViewportPort() = default;
        virtual void setNativePlanningPresentation(bool) {}
        virtual bool showProgramTrajectory(const QJsonObject&, QString& error) { error = "Trajectory preview unavailable"; return false; }
        virtual bool previewProgramTrajectoryDirection(const QJsonObject&, QString&) { return false; }
        // Live WORLD pose; follows a bound positioner even during playback.
        virtual bool userCoordinateFrame(simulation_project::TransformDesc&) const { return false; }
        virtual QJsonObject userCoordinateFrameState() const { return {}; }
        using RobotForwardKinematics = std::function<Eigen::Isometry3d(const std::vector<double>&)>;
        virtual RobotForwardKinematics robotForwardKinematics(const QString& robotId,
            const std::vector<std::string>& jointNames, bool includeTool) const = 0;
        virtual void setRobotJointValue(const QString& robotId, const QString& jointName, double value) = 0;
        virtual bool setRobotJointValues(const QString& robotId,
            const std::vector<std::string>& jointNames, const std::vector<double>& values) = 0;
        // Apply FANUC degrees/mm in model DOF order. Reject absent or ambiguous
        // matches; never silently truncate the received joint group.
        virtual bool setRobotJointValuesByDof(const std::vector<double>& values,
            QString* matchedRobotId = nullptr) { Q_UNUSED(values); if(matchedRobotId) matchedRobotId->clear(); return false; }
        // A frame ticket acknowledges composition/swap, not merely a queued repaint.
        // Hidden/suspended viewports leave it pending until presentation resumes.
        virtual quint64 requestFramePresentation() = 0;
        virtual bool isFramePresented(quint64 ticket) const = 0;
        virtual double robotJointValue(const QString& robotId, const QString& jointName, bool* ok = nullptr) const = 0;
        virtual SprayInspectionView createSprayInspectionView(QWidget* parent, const QString& robotId,
            const std::vector<std::string>& jointNames,
            const std::vector<simulation_project::TransformDesc>& trajectory) const
        { Q_UNUSED(parent); Q_UNUSED(robotId); Q_UNUSED(jointNames); Q_UNUSED(trajectory); return {}; }
        virtual void setSprayDirectionNegativeZ(bool negativeZ) = 0;
        virtual void setSprayRangeVisible(const QString& robotId, bool visible) = 0;
        virtual void setEndEffectorTraceVisible(const QString& robotId, bool visible) = 0;
        virtual void clearEndEffectorTrace() = 0;
        virtual void appendEndEffectorTraceSample() = 0;
        virtual void setTelemetryEndEffectorTraceVisible(bool visible) { Q_UNUSED(visible); }
        virtual void clearTelemetryEndEffectorTrace() {}
        virtual void appendTelemetryEndEffectorTraceSample(const QString& robotId) { Q_UNUSED(robotId); }
        virtual SprayMeasurementResult sprayMeasurementAtPose(const Eigen::Isometry3d& tcp,
            const QString& targetId, bool negativeZ) const
        { Q_UNUSED(tcp); Q_UNUSED(targetId); Q_UNUSED(negativeZ);
            return {false, 0., 0., QStringLiteral("TCP pose measurement unavailable")}; }
        virtual QJsonObject endEffectorTraceState() const { return {}; }
        virtual void appendEndEffectorTraceJointPath(const QString&,
            const std::vector<std::string>&, const std::vector<std::vector<double>>&) {}
        virtual SprayMeasurementResult sprayMeasurement(const QString& robotId) const = 0;
        virtual SprayMeasurementResult sprayMeasurement(const QString& robotId, const QString& targetId) const
        {
            Q_UNUSED(robotId);
            Q_UNUSED(targetId);
            return {false, 0.0, 0.0, QStringLiteral("Explicit spray target measurement unavailable")};
        }
        virtual void setTrajectoryControlPointOverlay(const QString& trajectoryId,
            const std::vector<simulation_project::TransformDesc>& points, bool showPoints = true, bool showOrientations = false) = 0;
        virtual void setTrajectoryControlPointLineVisible(bool visible) { Q_UNUSED(visible); }
        virtual void setTrajectoryDerivedPointOverlays(const QString& trajectoryId,
            const std::vector<simulation_project::TransformDesc>& surfacePoints, bool surfaceVisible,
            bool surfaceLineVisible,
            const std::vector<simulation_project::TransformDesc>& offsetPoints, bool offsetVisible,
            bool offsetLineVisible)
        { Q_UNUSED(trajectoryId); Q_UNUSED(surfacePoints); Q_UNUSED(surfaceVisible); Q_UNUSED(surfaceLineVisible); Q_UNUSED(offsetPoints); Q_UNUSED(offsetVisible); Q_UNUSED(offsetLineVisible); }
        virtual void setTrajectoryHighlightRange(int first, int last) { (void)first; (void)last; }
        virtual void clearTrajectoryControlPointOverlay(const QString& trajectoryId = QString()) = 0;
        // Workbench-owned overlays stay transient and are released on workbench exit.
        virtual void setCollisionSprayCenter(const Eigen::Vector3d&, bool) {}
        virtual bool setWorkbenchTrajectoryPreview(const QJsonObject&, bool, QString& error) {
            error = "Workbench trajectory preview unavailable";
            return false;
        }
        virtual bool previewWorkbenchTcpAxis(const QString&, const QString&, QString& error) {
            error = "TCP axis preview unavailable";
            return false;
        }
        virtual void setTrajectoryKinematicsVisibility(bool, bool, bool) {}
        virtual void setPredictedTrajectoryKinematics(const QJsonArray&) {}
    };

    struct RobotQtViewerViewportLoadResult
    {
        bool success = false;
        QString errorMessage;
    };

    struct CoatingTrajectoryPreviewPoint
    {
        double positionX = 0.0;
        double positionY = 0.0;
        double positionZ = 0.0;
        double directionX = 1.0;
        double directionY = 0.0;
        double directionZ = 0.0;
        double frameXAxisX = 1.0;
        double frameXAxisY = 0.0;
        double frameXAxisZ = 0.0;
        double frameYAxisX = 0.0;
        double frameYAxisY = 1.0;
        double frameYAxisZ = 0.0;
        double frameZAxisX = 0.0;
        double frameZAxisY = 0.0;
        double frameZAxisZ = 1.0;
        bool sprayEnabled = false;
        bool startsNewSegment = false;
        // Explicit coating target in world coordinates (meters).
        bool hasTcpPoint = false;
        double tcpPointX = 0.0;
        double tcpPointY = 0.0;
        double tcpPointZ = 0.0;
    };

    struct CoatingPredictionDebugTriangle
    {
        double ax = 0.0;
        double ay = 0.0;
        double az = 0.0;
        double bx = 0.0;
        double by = 0.0;
        double bz = 0.0;
        double cx = 0.0;
        double cy = 0.0;
        double cz = 0.0;
    };

    struct CoatingPredictionDebugPoint
    {
        double positionX = 0.0;
        double positionY = 0.0;
        double positionZ = 0.0;
        double directionX = 1.0;
        double directionY = 0.0;
        double directionZ = 0.0;
    };

    struct CoatingPredictionDebugState
    {
        bool visible = false;
        QString objectId;
        std::vector<CoatingPredictionDebugTriangle> seedTriangles;
        std::vector<CoatingPredictionDebugTriangle> cylindricalTriangles;
        std::vector<CoatingPredictionDebugTriangle> localSectorTriangles;
        std::vector<std::uint32_t> localSectorVertexIndices;
        std::vector<CoatingPredictionDebugPoint> profileLinePoints;
        std::vector<CoatingPredictionDebugPoint> selectedProfileLinePoints;
        std::vector<CoatingPredictionDebugPoint> sprayPoints;
        double axisOriginX = 0.0;
        double axisOriginY = 0.0;
        double axisOriginZ = 0.0;
        double axisDirectionX = 0.0;
        double axisDirectionY = 0.0;
        double axisDirectionZ = 1.0;
        double axisLength = 1.0;
        double markerRadius = 0.002;
    };

    struct CoatingPredictionDebugVisibility
    {
        bool cylindricalSurface = true;
        bool rotationAxis = true;
        bool localSector = true;
        bool sprayPoints = true;
    };

    class IRobotQtViewerDocumentViewportPort
    {
    public:
        virtual ~IRobotQtViewerDocumentViewportPort() = default;

        virtual RobotQtViewerViewportLoadResult loadProjectDocument(
            const simulation_project::ProjectDocument& document,
            const std::filesystem::path& basePath) = 0;
    };

    class IRobotQtViewerSelectionViewportPort
    {
    public:
        virtual ~IRobotQtViewerSelectionViewportPort() = default;

        virtual void selectRobotMount(
            const QString& robotId,
            const QString& linkName,
            const QString& robotMountId) = 0;
        virtual void selectObjectFrame(const QString& objectId, const QString& frameId) = 0;
        virtual void selectRobotLink(const QString& robotId, const QString& linkName) = 0;
        virtual void selectRobotJointFrame(const QString& robotId, const QString& jointName) = 0;
        virtual void setActiveToolFrameRobot(const QString& robotId) = 0;
        virtual void selectSceneObject(const QString& objectId) = 0;
        virtual void selectMountedAttachment(const QString& attachmentId) = 0;
        virtual void focusMountFrameLink(const QString& robotId, const QString& linkName) = 0;
        virtual void clearMountFrameLinkFocus() = 0;
        virtual void focusObjectFrameObject(const QString& objectId) = 0;
        virtual void clearObjectFrameObjectFocus() = 0;
        virtual void focusMountedAttachment(const QString& attachmentId) = 0;
        virtual void clearMountedAttachmentFocus() = 0;
    };

    class IRobotQtViewerAssemblyViewportPort
    {
    public:
        virtual ~IRobotQtViewerAssemblyViewportPort() = default;

        virtual bool setActivePreviewRobotMount(const QString& robotMountId) = 0;
        virtual bool previewRobotMountTransform(
            const QString& robotMountId,
            const simulation_project::TransformDesc& transform) = 0;
        virtual bool previewMountedAttachmentTransform(
            const QString& attachmentId,
            const simulation_project::TransformDesc& transform) = 0;
        virtual bool previewAttachmentAsset(
            const simulation_project::AttachmentAssetDesc& asset) = 0;
        virtual bool previewAttachmentBinding(
            const simulation_project::BindFramesRequest& request) = 0;
        virtual void clearAttachmentBindingPreview() = 0;
        virtual bool previewRobotMountLink(
            const QString& robotMountId,
            const QString& linkName) = 0;
        virtual bool upsertPreviewRobotMount(const simulation_project::RobotMountDesc& mount) = 0;
        virtual bool removePreviewRobotMount(const QString& robotMountId) = 0;
        virtual void previewRobotBaseTransform(
            const QString& robotId,
            const simulation_project::TransformDesc& transform) = 0;
        virtual void previewSceneObjectTransform(
            const QString& objectId,
            const simulation_project::TransformDesc& transform) = 0;
        virtual bool commitSceneObjectTransform(
            const QString& objectId,
            const simulation_project::TransformDesc& transform) = 0;
        // Commit both object poses and the trajectory frame metadata in one scene update.
        virtual bool applyWorkpiecePlacementDocument(const simulation_project::ProjectDocument&) { return false; }
        virtual bool applyTrajectoryMetadataDocument(const simulation_project::ProjectDocument& document) { return applyWorkpiecePlacementDocument(document); }
        virtual bool removeSceneObject(const QString& objectId) = 0;
        virtual bool previewObjectFrameTransform(
            const QString& objectId,
            const QString& frameId,
            const simulation_project::TransformDesc& transform) = 0;
        virtual bool upsertPreviewObjectFrame(
            const QString& objectId,
            const simulation_project::ObjectFrameDesc& frame) = 0;
        virtual bool setActiveMountedAttachment(const QString& attachmentId) = 0;
        virtual void setToolFrameVisibility(
            const RobotQtViewerToolFrameVisibility& visibility) = 0;
        virtual void setRobotMountFrameVisibility(
            bool selectedLinkFrameVisible,
            bool mountFrameVisible) = 0;
        virtual void setPinnedRobotMountFrames(const QStringList& robotMountIds) = 0;
        virtual bool mountedToolWorldTransform(const QString&,
            simulation_project::TransformDesc&) const { return false; }
    };

    class IRobotQtViewerCollisionViewportPort
    {
    public:
        virtual ~IRobotQtViewerCollisionViewportPort() = default;

        virtual void previewObjectCollisionModelVariant(
            const QString& objectId,
            const QString& variantId) = 0;
        virtual void clearObjectCollisionModelVariantPreview() = 0;
        virtual void previewCollisionPairTargets(
            const QString& robotAId,
            const QString& linkAName,
            const QString& objectAId,
            const QString& attachmentAId,
            const QString& robotBId,
            const QString& linkBName,
            const QString& objectBId,
            const QString& attachmentBId) = 0;
        virtual std::filesystem::path projectBasePath() const = 0;
        virtual bool refreshCollisionConfiguration(
            const simulation_project::ProjectDocument& document,
            const std::filesystem::path& basePath) = 0;
        virtual void setCollisionGeometryVisible(bool visible) = 0;
        virtual bool collisionQueriesEnabled() const = 0;
        virtual bool virtualBafflesVisible() const { return false; }
        virtual void setVirtualBafflesVisible(bool visible) { Q_UNUSED(visible); }
        virtual bool setCollisionQueriesEnabled(bool enabled) = 0;
        virtual bool setActiveCollisionDetector(const QString& detectorId) = 0;
        virtual bool refreshCollisionDetectorNearest(const QString& detectorId) = 0;
        virtual bool setCollisionDetectorEnabled(const QString& detectorId, bool enabled) = 0;
        virtual bool setCollisionDetectorVisible(const QString& detectorId, bool visible) = 0;
        virtual bool updateCollisionDetectorRuntimeOptions(
            const simulation_project::CollisionDetectorDesc& detector) = 0;
        virtual bool rebuildCollisionDetectorsFromDocument(
            const simulation_project::ProjectDocument& document) = 0;
        virtual bool removeCollisionDetector(const QString& detectorId) = 0;
        virtual bool setVisibleRobotCollisionVariant(
            const QString& robotId,
            const QString& linkName,
            const QString& variantId) = 0;
        virtual QString visibleRobotCollisionVariant(
            const QString& robotId,
            const QString& linkName) const = 0;
        virtual CollisionRuntimeRobotSummary robotCollisionSummary(
            const QString& robotId) const = 0;
        virtual std::vector<CollisionRuntimeDetectorInfo> collisionRuntimeDetectors() const = 0;
        virtual bool generateRobotCollisionProxies(
            const QString& robotId,
            const QString& linkName,
            const CollisionRuntimeProxyRequest& request,
            std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const = 0;
        virtual bool generateRobotCollisionProxiesFromExistingCollision(
            const QString& robotId,
            const QString& linkName,
            const CollisionRuntimeProxyRequest& request,
            std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const = 0;
        virtual bool generateRobotCollisionProxiesFromExistingCollision(
            const QString& robotId,
            const CollisionRuntimeProxyRequest& request,
            std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const = 0;
        virtual bool generateRobotCollisionCoacdFromVisual(
            const QString& robotId,
            const QString& linkName,
            std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const = 0;
        virtual bool generateRobotCollisionCoacdFromExistingCollision(
            const QString& robotId,
            const QString& linkName,
            std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const = 0;
        virtual bool generateObjectCollisionCoacdFromVisual(
            const QString& objectId,
            std::vector<simulation_project::ObjectCollisionElementOverrideDesc>& elements) const = 0;
        virtual bool generateMissingRobotCollisionProxies(
            const QString& robotId,
            const CollisionRuntimeProxyRequest& request,
            std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const = 0;
        virtual bool evaluateRobotCollisionProxyQuality(
            const QString& robotId,
            const QString& linkName,
            const CollisionRuntimeProxyRequest& request,
            const std::vector<simulation_project::CollisionElementOverrideDesc>& elements,
            bool useExistingCollisionInput,
            CollisionRuntimeProxyQualitySummary& summary) const = 0;
        virtual void setActiveCollisionDetectorOnly(bool enabled) { Q_UNUSED(enabled); }
    };

    class IRobotQtViewerVisualizationViewportPort :
        public smrobot::visualization::ICustomMeshScene
    {
    public:
        virtual ~IRobotQtViewerVisualizationViewportPort() = default;
        virtual void focusCoatingObject(const QString& objectId, double duration = 0.3)
        {
            (void)objectId;
            (void)duration;
        }

        virtual bool applySurfaceScalarOverlay(
            const smrobot::visualization::SurfaceScalarOverlay& overlay,
            QString* errorMessage,
            bool blackOutsideRange = false)
        {
            (void)overlay;
            (void)blackOutsideRange;
            if(errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Surface scalar overlays are not supported by this viewport.");
            }
            return false;
        }
        virtual bool applySurfaceScalarOverlayModel(
            const smrobot::visualization::SurfaceScalarOverlay& overlay,
            const assetcore::ModelDesc& model,
            QString* errorMessage,
            bool blackOutsideRange = false)
        {
            (void)overlay;
            (void)model;
            (void)blackOutsideRange;
            if(errorMessage != nullptr) {
                *errorMessage = QStringLiteral(
                    "Custom surface scalar overlay models are not supported by this viewport.");
            }
            return false;
        }
        virtual bool setCoatingPredictionModel(
            const QString& objectId,
            const assetcore::ModelDesc& model,
            QString* errorMessage)
        {
            (void)objectId;
            (void)model;
            if(errorMessage != nullptr) {
                *errorMessage = QStringLiteral(
                    "Custom coating prediction models are not supported by this viewport.");
            }
            return false;
        }
        virtual bool clearCoatingPredictionModel(const QString& objectId)
        {
            (void)objectId;
            return false;
        }
        virtual bool setSurfaceScalarOverlayVisible(const QString& objectId, bool visible)
        {
            (void)objectId;
            (void)visible;
            return false;
        }
        virtual bool clearSurfaceScalarOverlay(const QString& objectId)
        {
            (void)objectId;
            return false;
        }
        virtual void setSurfaceScalarProbeEnabled(bool enabled, const QString& objectId)
        {
            (void)enabled;
            (void)objectId;
        }
        virtual void beginRotationSurfacePick()
        {
        }
        virtual void setCoatingTrajectoryPreview(
            const std::vector<CoatingTrajectoryPreviewPoint>& points,
            bool visible,
            bool showTrajectoryLines = true,
            bool showSprayPointFrames = true,
            bool showTcpPoints = false)
        {
            (void)points;
            (void)visible;
            (void)showTrajectoryLines;
            (void)showSprayPointFrames;
            (void)showTcpPoints;
        }
        virtual bool setCoatingTrajectoryPreviewVisible(
            bool visible,
            bool showTrajectoryLines = true,
            bool showSprayPointFrames = true,
            bool showTcpPoints = false)
        {
            (void)visible;
            (void)showTrajectoryLines;
            (void)showSprayPointFrames;
            (void)showTcpPoints;
            return false;
        }
        virtual void setCoatingPredictionDebugState(
            const CoatingPredictionDebugState& state)
        {
            (void)state;
        }
        virtual void setCoatingPredictionDebugVisibility(
            const CoatingPredictionDebugVisibility& visibility)
        {
            (void)visibility;
        }
        virtual void clearCoatingPredictionDebugState()
        {
        }
        virtual bool setCoatingModelVisible(const QString& objectId, bool visible)
        {
            (void)objectId;
            (void)visible;
            return false;
        }
        virtual void setCoatingModelVisibilities(const QHash<QString, bool>& visibility)
        {
            (void)visibility;
        }
        virtual void clearCoatingModelVisibility(const QString& objectId)
        {
            (void)objectId;
        }
        // Empty ID restores the project scene view.
        virtual void setCoatingWorkpieceView(const QString&) {}
        virtual void setCoatingAnalysisView(bool active)
        {
            (void)active;
        }
        virtual void setGpuPredictionBusy(bool busy)
        {
            (void)busy;
        }
        virtual bool setSceneObjectVisibilityOverride(const QString& objectId, bool visible) = 0;
        virtual bool clearSceneObjectVisibilityOverride(const QString& objectId) = 0;
    };
}
