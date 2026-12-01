#pragma once
class QMenu;
class QJsonObject;
class QJsonArray;
class QContextMenuEvent;
#include <AssetCore/ModelDesc.h>

#include "ProjectScene.h"
#include "RobotCollisionModelInspector.h"
#include "RobotCollisionProxyGenerator.h"

#include <SimulationProject/ProjectDocument.h>

#include <QOpenGLWidget>
#include <QPoint>
#include <QString>
#include <QStringList>
#include <QJsonObject>

#include <cstddef>
#include <chrono>
#include <filesystem>
#include <memory>
#include <vector>

class QMouseEvent;
class QEvent;
class QKeyEvent;
class QTimer;
class QMenu;
class QToolButton;
class QWheelEvent;
struct RobotViewportCameraStreamState;
namespace simulation_project
{
    struct ProjectDocument;
}

class RobotViewport :
    public QOpenGLWidget,
    public smrobot::visualization::ICustomMeshScene
{
    Q_OBJECT

public:
    explicit RobotViewport(QWidget* parent = nullptr);
    ~RobotViewport() override;

    void setJointPreview(int degrees);
    void setRobotSummary(const char* name, std::size_t linkCount, std::size_t jointCount);
    bool loadProjectDocument(
        const simulation_project::ProjectDocument& document,
        const std::filesystem::path& basePath);
    std::filesystem::path projectBasePath() const;
    void setDefaultBackgroundColor(const simulation_project::ColorDesc& color);
    void setEnvironmentPreset(ProjectSceneEnvironmentPreset preset);
    ProjectSceneEnvironmentPreset environmentPreset() const;
    bool setEnvironmentSelection(const ProjectSceneEnvironmentSelection& selection, std::string* error = nullptr);
    ProjectSceneEnvironmentSelection environmentSelection() const;
    bool environmentSceneInitialized() const;
    bool refreshCollisionConfiguration(
        const simulation_project::ProjectDocument& document,
        const std::filesystem::path& basePath);
    QString lastError() const;
    bool loadToolAssetPreview(
        const simulation_project::AttachmentAssetDesc& asset,
        const std::filesystem::path& basePath);
    bool setActivePreviewRobotMount(const QString& robotMountId);
    bool setPreviewRobotMountTransform(
        const QString& robotMountId,
        const simulation_project::TransformDesc& transform);
    bool setPreviewMountedAttachmentTransform(
        const QString& attachmentId,
        const simulation_project::TransformDesc& transform);
    bool setPreviewAttachmentAsset(const simulation_project::AttachmentAssetDesc& asset);
    bool setPreviewRobotMountLink(
        const QString& robotMountId,
        const QString& linkName);
    bool upsertPreviewRobotMount(const simulation_project::RobotMountDesc& mount);
    bool removePreviewRobotMount(const QString& robotMountId);
    void setRobotMountFrameVisibility(bool selectedLinkFrameVisible, bool mountFrameVisible);
    void setPinnedRobotMountFrames(const QStringList& robotMountIds);
    void focusMountFrameLink(const QString& robotId, const QString& linkName);
    void clearMountFrameLinkFocus();
    void focusObjectFrameObject(const QString& objectId);
    void clearObjectFrameObjectFocus();
    void focusMountedAttachment(const QString& attachmentId);
    void clearMountedAttachmentFocus();
    void previewObjectCollisionModelVariant(const QString& objectId, const QString& variantId);
    void clearObjectCollisionModelVariantPreview();
    void previewCollisionPairTargets(
        const QString& robotAId,
        const QString& linkAName,
        const QString& objectAId,
        const QString& attachmentAId,
        const QString& robotBId,
        const QString& linkBName,
        const QString& objectBId,
        const QString& attachmentBId);
    void selectRobotLink(const QString& robotId, const QString& linkName);
    void selectRobotJointFrame(const QString& robotId, const QString& jointName);
    void selectRobotMount(const QString& robotId, const QString& linkName, const QString& robotMountId);
    void selectSceneObject(const QString& objectId);
    void selectMountedAttachment(const QString& attachmentId);
    void selectToolAttachment(const QString& attachmentId);
    void previewRobotBaseTransform(
        const QString& robotId,
        const simulation_project::TransformDesc& transform);
    void setRobotJointValue(
        const QString& robotId,
        const QString& jointName,
        double value);
    bool setRobotJointValues(const QString& robotId,
        const std::vector<std::string>& jointNames, const std::vector<double>& values);
    bool setRobotControllerJointValuesByDof(const QString& preferredRobotId,
        const std::vector<double>& values, QString* matchedRobotId = nullptr);
    bool setRobotJointValuesByDof(const std::vector<double>& values, QString* matchedRobotId = nullptr);
    // GUI presentation fence; does not change robot/runtime state.
    quint64 requestFramePresentation();
    bool isFramePresented(quint64 ticket) const;
    double robotJointValue(
        const QString& robotId,
        const QString& jointName,
        bool* ok = nullptr) const;
    void setRobotAutoMotion(
        const QString& robotId,
        bool enabled,
        double amplitude,
        double speed);
    void previewSceneObjectTransform(
        const QString& objectId,
        const simulation_project::TransformDesc& transform);
    bool setSceneObjectTransform(
        const QString& objectId,
        const simulation_project::TransformDesc& transform);
    bool removeSceneObject(const QString& objectId);
    void selectObjectFrame(const QString& objectId, const QString& frameId);
    bool previewObjectFrameTransform(
        const QString& objectId,
        const QString& frameId,
        const simulation_project::TransformDesc& transform);
    bool upsertPreviewObjectFrame(
        const QString& objectId,
        const simulation_project::ObjectFrameDesc& frame);
    bool setRobotMountTransform(
        const QString& robotMountId,
        const simulation_project::TransformDesc& transform);
    bool setMountedAttachmentTransform(
        const QString& attachmentId,
        const simulation_project::TransformDesc& transform);
    bool setToolAttachmentTransform(
        const QString& attachmentId,
        const simulation_project::TransformDesc& transform);
    bool setToolAssetMountToVisual(
        const QString& assetId,
        const simulation_project::TransformDesc& transform);
    bool setToolAssetTcp(
        const QString& assetId,
        const simulation_project::TransformDesc& transform);
    bool setToolAssetPreviewMountToVisual(
        const simulation_project::TransformDesc& transform);
    bool setToolAssetPreviewTcp(
        const simulation_project::TransformDesc& transform);
    void setCollisionGeometryVisible(bool visible);
    bool setVisibleRobotCollisionVariant(
        const QString& robotId,
        const QString& linkName,
        const QString& variantId);
    QString visibleRobotCollisionVariant(
        const QString& robotId,
        const QString& linkName) const;
    std::vector<ProjectScene::CollisionDetectorInfo> collisionDetectors() const;
    bool collisionQueriesEnabled() const;
    void setNativePlanningPresentation(bool active);
    std::string virtualBaffleStatus();
    bool virtualBafflesVisible() const;
    void setVirtualBafflesVisible(bool visible);
    bool setCollisionQueriesEnabled(bool enabled);
    bool setActiveCollisionDetector(const QString& id);
    void setActiveCollisionDetectorOnly(bool enabled);
    bool refreshCollisionDetectorNearest(const QString& id);
    bool setCollisionDetectorEnabled(const QString& id, bool enabled);
    bool setCollisionDetectorVisible(const QString& id, bool visible);
    bool updateCollisionDetectorRuntimeOptions(const simulation_project::CollisionDetectorDesc& desc);
    bool applyToolTcpDocument(const simulation_project::ProjectDocument& document);
    void setToolTcpPreview(const QString& attachmentId, const simulation_project::TransformDesc& pose);
    void clearToolTcpPreview();
    void setSelectedToolTcp(const QString& assetId, const QString& frameId);
    bool applyUserCoordinateFrameDocument(const simulation_project::ProjectDocument& document);
    bool applyTrajectoryMetadataDocument(const simulation_project::ProjectDocument& document);
    bool loadTrajectoryRecord(const QJsonObject& trajectory, QString& error, bool show = true);
    bool hideStoredTrajectory(const QString& id, QString& error);
    bool showStoredTrajectory(const QString& id, QString& error);
    bool deleteStoredTrajectory(const QString& id, QString& error);
    bool previewSprayDirection(const QJsonObject& trajectory, QString& error);
    bool renderTrajectoryRecord(const QJsonObject& trajectory, QString& error);
    bool showProgramTrajectory(const QJsonObject& trajectory, QString& error);
    void setCollisionSprayCenter(const Eigen::Vector3d& position, bool visible);
    bool setWorkbenchTrajectoryPreview(const QJsonObject& trajectory, bool active, QString& error);
    bool previewWorkbenchTcpAxis(const QString& axis, const QString& robotId, QString& error);
    bool previewProgramTrajectoryDirection(const QJsonObject& trajectory, QString& error);
    std::vector<ProjectScene::CoatingTrajectoryPreviewPoint> trajectoryPreviewPoints() const;
    bool rebuildCollisionDetectorsFromDocument(const simulation_project::ProjectDocument& document);
    simulation_project::ProjectDocument runtimeDocumentSnapshot() const;
    bool removeCollisionDetector(const QString& id);
    bool generateRobotCollisionProxy(
        const QString& robotId,
        const QString& linkName,
        const QString& proxyType,
        simulation_project::CollisionElementOverrideDesc& element) const;
    bool generateRobotCollisionProxies(
        const QString& robotId,
        const QString& linkName,
        const RobotCollisionProxyRequest& request,
        std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const;
    bool generateRobotCollisionProxiesFromExistingCollision(
        const QString& robotId,
        const QString& linkName,
        const RobotCollisionProxyRequest& request,
        std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const;
    bool generateRobotCollisionProxiesFromExistingCollision(
        const QString& robotId,
        const RobotCollisionProxyRequest& request,
        std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const;
    bool generateRobotCollisionCoacdFromVisual(
        const QString& robotId,
        const QString& linkName,
        std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const;
    bool generateRobotCollisionCoacdFromExistingCollision(
        const QString& robotId,
        const QString& linkName,
        std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const;
    bool generateObjectCollisionCoacdFromVisual(
        const QString& objectId,
        std::vector<simulation_project::ObjectCollisionElementOverrideDesc>& elements) const;
    bool evaluateRobotCollisionProxyQuality(
        const QString& robotId,
        const QString& linkName,
        const RobotCollisionProxyRequest& request,
        const std::vector<simulation_project::CollisionElementOverrideDesc>& elements,
        bool useExistingCollisionInput,
        RobotCollisionProxyQualitySummary& summary) const;
    bool generateMissingRobotCollisionProxies(
        const QString& robotId,
        const QString& proxyType,
        std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const;
    bool generateMissingRobotCollisionProxies(
        const QString& robotId,
        const RobotCollisionProxyRequest& request,
        std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const;
    RobotCollisionRobotSummary robotCollisionSummary(
        const QString& robotId) const;
    std::vector<ProjectScene::MountedAttachmentInfo> mountedAttachments() const;
    bool mountedToolWorldTransform(const QString& attachmentId,
        simulation_project::TransformDesc& transform) const;
    std::vector<ProjectScene::ToolAttachmentInfo> toolAttachments() const;
    bool robotLinkTransform(const std::string& robotId, const std::string& linkName,
        simulation_project::TransformDesc& transform) const;
    bool setActiveMountedAttachment(const QString& id);
    bool setActiveToolAttachment(const QString& id);
    void setActiveToolFrameRobot(const QString& robotId);
    void setToolFrameVisibility(const ProjectScene::ToolFrameVisibility& visibility);
    ProjectScene::RobotForwardKinematics robotForwardKinematics(const QString& robotId,
        const std::vector<std::string>& jointNames, bool includeTool) const;
    void setSprayInspectionSample(const QString& robotId, const std::vector<std::string>& names,
        const std::vector<double>& joints, const ProjectScene::SprayMeasurement& measurement);
    void focusSprayInspection();
    void setSprayDirectionNegativeZ(bool negativeZ);
    void setSprayRangeVisible(const QString& robotId, bool visible);
    void setEndEffectorTraceVisible(const QString& robotId, bool visible);
    void clearEndEffectorTrace();
    void appendEndEffectorTraceSample();
    void setTelemetryEndEffectorTraceVisible(bool visible);
    void clearTelemetryEndEffectorTrace();
    void appendTelemetryEndEffectorTraceSample(const QString& robotId);
    ProjectScene::SprayMeasurement sprayMeasurementAtPose(const Eigen::Isometry3d& tcp, const QString& targetId, bool negativeZ) const;
    QJsonObject endEffectorTraceState() const;
    void setTrajectoryKinematicsVisibility(bool active, bool speed, bool acceleration);
    void setPredictedTrajectoryKinematics(const QJsonArray& points);
    void appendEndEffectorTraceJointPath(const QString& robotId,
        const std::vector<std::string>& jointNames, const std::vector<std::vector<double>>& samples);
    ProjectScene::SprayMeasurement sprayMeasurement(const QString& robotId) const;
    ProjectScene::SprayMeasurement sprayMeasurement(const QString& robotId, const QString& targetId) const;
    std::vector<ProjectScene::RobotLinkMaterialInfo> robotLinkMaterials(
        const QString& robotId,
        const QString& linkName) const;
    void setCameraView(ProjectSceneCameraView view);
    void resetCamera();
    void setInteractionMode(ProjectSceneInteractionMode mode);
    ProjectSceneInteractionMode interactionMode() const;
    bool applySurfaceScalarOverlayModel(
        const smrobot::visualization::SurfaceScalarOverlay& overlay,
        const assetcore::ModelDesc& model,
        QString* errorMessage = nullptr,
        bool blackOutsideRange = false);
    bool setCoatingPredictionModel(
        const QString& objectId,
        const assetcore::ModelDesc& model,
        QString* errorMessage = nullptr);
    bool clearCoatingPredictionModel(const QString& objectId);
    void setCoatingTrajectoryPreview(
        const std::vector<ProjectScene::CoatingTrajectoryPreviewPoint>& points,
        bool visible,
        bool showTrajectoryLines = true,
        bool showSprayPointFrames = true,
        bool showTcpPoints = false);
    bool setCoatingTrajectoryPreviewVisible(
        bool visible,
        bool showTrajectoryLines = true,
        bool showSprayPointFrames = true,
        bool showTcpPoints = false);
    void setCoatingPredictionDebugState(
        const ProjectScene::CoatingPredictionDebugState& state);
    void setCoatingPredictionDebugVisibility(
        const ProjectScene::CoatingPredictionDebugVisibility& visibility);
    void clearCoatingPredictionDebugState();
    bool setCoatingModelVisible(const QString& objectId, bool visible);
    void setCoatingModelVisibilities(
        const std::unordered_map<std::string, bool>& visibility);
    void clearCoatingModelVisibility(const QString& objectId);
    void setCoatingAnalysisView(bool active);
    void setCoatingWorkpieceView(const QString& objectId);
    void focusCoatingObject(const QString& objectId, double duration = 0.3);
    void beginCoatingSurfacePick();
    bool applySurfaceScalarOverlay(
        const smrobot::visualization::SurfaceScalarOverlay& overlay,
        QString* errorMessage = nullptr,
        bool blackOutsideRange = false);
    bool setSurfaceScalarOverlayVisible(const QString& objectId, bool visible);
    bool clearSurfaceScalarOverlay(const QString& objectId);
    void setFreeformPlanningViewActive(bool active);
    bool setSceneObjectVisibilityOverride(const QString& objectId, bool visible);
    bool clearSceneObjectVisibilityOverride(const QString& objectId);
    void clearSceneObjectVisibilityOverrides();
    bool sceneObjectVisible(const QString& objectId, bool& visible) const;
    bool sceneRobotVisible(const QString& robotId, bool& visible) const;
    void setTrajectoryControlPointOverlay(
        const QString& trajectoryId,
        const std::vector<simulation_project::TransformDesc>& controlPoints, bool showPoints = true, bool showOrientations = false);
    void setTrajectoryControlPointLineVisible(bool visible);
    void setTrajectoryDerivedPointOverlays(
        const QString& trajectoryId,
        const std::vector<simulation_project::TransformDesc>& surfacePoints, bool surfaceVisible,
        bool surfaceLineVisible,
        const std::vector<simulation_project::TransformDesc>& offsetPoints, bool offsetVisible,
        bool offsetLineVisible);
    void setTrajectoryHighlightRange(int first, int last);
    void clearTrajectoryControlPointOverlay(const QString& trajectoryId = QString());
    smrobot::visualization::CustomMeshResult upsertCustomMesh(
        const smrobot::visualization::CustomMeshDesc& desc,
        smrobot::visualization::CustomMeshHandle& handle) override;
    smrobot::visualization::CustomMeshResult updateCustomMeshGeometry(
        smrobot::visualization::CustomMeshHandle handle,
        const smrobot::visualization::MeshData& mesh) override;
    smrobot::visualization::CustomMeshResult updateCustomMeshColors(
        smrobot::visualization::CustomMeshHandle handle,
        const std::vector<smrobot::visualization::Color4f>& colors) override;
    smrobot::visualization::CustomMeshResult setCustomMeshTransform(
        smrobot::visualization::CustomMeshHandle handle,
        const smrobot::visualization::TransformMatrix& transform) override;
    smrobot::visualization::CustomMeshResult setCustomMeshAppearance(
        smrobot::visualization::CustomMeshHandle handle,
        const smrobot::visualization::MeshAppearance& appearance) override;
    smrobot::visualization::CustomMeshResult setCustomMeshVisible(
        smrobot::visualization::CustomMeshHandle handle,
        bool visible) override;
    smrobot::visualization::CustomMeshResult removeCustomMesh(
        smrobot::visualization::CustomMeshHandle handle) override;
    smrobot::visualization::CustomMeshResult clearCustomMeshes(
        const std::string& ownerId) override;
    void setSurfaceScalarProbeEnabled(bool enabled, const QString& objectId = QString());
    QStringList cameraIds() const;
    bool setCameraStreamRunning(const QString& cameraId, bool running);
    bool setCameraPreviewVisible(const QString& cameraId, bool visible);
    void setAllCameraStreamsRunning(bool running);
    void setAllCameraPreviewsVisible(bool visible);

signals:
    void environmentCommitted();
    void environmentSceneReady();
    void environmentRestoreFailed(const QString& error);
    void robotLinksAvailable(
        const QString& robotId,
        const QString& robotName,
        const QStringList& links,
        const QStringList& joints,
        const QStringList& movableJoints,
        const QStringList& movableJointTypes);
    void sceneObjectAvailable(
        const QString& objectId,
        const QString& objectName);
    void robotStateUpdated();
    void backgroundDoubleClicked();
    void scenePicked(
        const QString& kind,
        const QString& robotId,
        const QString& linkName,
        const QString& robotMountId,
        const QString& mountedAttachmentId,
        const QString& sceneObjectId);
    void coatingSurfacePicked(const QString& objectId, quint32 triangleIndex, double x, double y, double z, double nx, double ny, double nz);
    void coatingContextMenuRequested(QMenu* menu);
    void coatingSurfaceScalarHovered(const QString& objectId, double value, double x, double y, double z, const QPoint& position, bool hit);
    void surfaceScalarHovered(
        const QString& objectId,
        double value,
        const QPoint& viewportPosition,
        bool hit);

protected:
    void initializeGL() override;
    void resizeGL(int width, int height) override;
    void paintGL() override;
    void contextMenuEvent(QContextMenuEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void leaveEvent(QEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;

private:
    void showCoatingContextMenu(const QPoint& globalPosition);
    bool trajectoryWorldTransform(const QJsonObject& trajectory, Eigen::Isometry3d& world, QString& error) const;
    bool refreshStoredTrajectoryPreview(QString& error, bool discardTransient = false);
    bool updateWorkbenchTcpAxis(QString& error);
    using Clock = std::chrono::steady_clock;

    void releaseScene() noexcept;
    bool initializeSceneWithCurrentContext(bool releaseContext);
    void publishRobotLinks();
    void syncCameraStreams();
    void clearCameraStreams();
    void rebuildCameraStreamsMenu();
    double renderDueCameraStreams();
    RobotViewportCameraStreamState* cameraStream(const QString& cameraId) const;
    void layoutNewCameraPreview(RobotViewportCameraStreamState& stream, int index);
    void tileCameraPreviews();
    void updateCameraOverlayGeometry();

    int m_jointPreviewDegrees = 0;
    std::string m_sdkPreviewRobot;
    std::vector<std::string> m_sdkPreviewNames;
    std::vector<double> m_sdkPreviewValues;
    Clock::time_point m_sdkPreviewExpiry;
    Clock::time_point m_manualJointControlExpiry;
    std::string m_manualJointControlRobot;
    QString m_inspectionRobot;
    std::vector<std::string> m_inspectionNames;
    std::vector<double> m_inspectionJoints;
    ProjectScene::SprayMeasurement m_inspectionMeasurement;
    bool m_inspectionPending = false;
    bool m_inspectionFocusPending = false;
    QString m_robotName;
    std::size_t m_linkCount = 0;
    std::size_t m_jointCount = 0;
    std::unique_ptr<ProjectScene> m_scene;
    bool m_collisionQueriesSuspended = false;
    bool m_freeformPlanningViewActive = false;
    bool m_nativePlanningPresentation = false;
    bool m_coatingTrajectoryPreviewOwned = false;
    QJsonObject m_programTrajectoryPreview;
    bool m_workbenchTrajectoryPreviewActive = false;
    QString m_workbenchTcpAxis;
    QString m_workbenchTcpRobot;
    bool m_programTrajectoryHidden = false;
    bool m_runKinematicsActive = false;
    bool m_runSpeedLabelsVisible = false;
    bool m_runAccelerationLabelsVisible = false;
    std::vector<ProjectScene::CoatingTrajectoryPreviewPoint> m_predictedKinematicsLabels;
    Eigen::Isometry3d m_programTrajectoryWorld = Eigen::Isometry3d::Identity();
    bool m_programTrajectoryWorldValid = false;
    friend class RwsPythonBridge;
    friend class RwsRemoteFeatureBridge;
    simulation_project::ColorDesc m_defaultBackgroundColor;
    ProjectSceneEnvironmentPreset m_environmentPreset = ProjectSceneEnvironmentPreset::Factory;
    ProjectSceneEnvironmentSelection m_environmentSelection;
    simulation_project::ProjectDocument m_pendingProjectDocument;
    std::filesystem::path m_pendingProjectBasePath;
    QTimer* m_updateTimer = nullptr;
    quint64 m_requestedFrameTicket = 0;
    quint64 m_renderedFrameTicket = 0;
    quint64 m_presentedFrameTicket = 0;
    QToolButton* m_cameraStreamsButton = nullptr;
    QMenu* m_cameraStreamsMenu = nullptr;
    std::vector<std::unique_ptr<RobotViewportCameraStreamState>> m_cameraStreams;
    std::size_t m_cameraRoundRobinIndex = 0;
    QPoint m_lastMousePos;
    QPoint m_mousePressPos;
    bool m_cameraDraggedSincePress = false;
    bool m_rightClickPending = false;
    QString m_lastError;
    Clock::time_point m_startTime;
    ProjectSceneInteractionMode m_interactionMode = ProjectSceneInteractionMode::Browse;
    bool m_treePublished = false;
    bool m_hasPendingProjectDocument = false;
    bool m_coatingSurfacePick = false;
    bool m_surfaceScalarProbeEnabled = false;
    bool m_firstPaintPending = true;
    bool m_cameraDragFramePending = false;
    QString m_surfaceScalarProbeObjectId;
    Clock::time_point m_lastSurfaceScalarProbeTime;
};
