#pragma once
#include <AssetCore/ModelDesc.h>

#include <memory>
#include <limits>
#include <functional>
#include <Eigen/Geometry>
#include <filesystem>
#include <string>
#include <vector>

#include <SimulationProject/ProjectDocument.h>
#include <VisualizationSDK/CustomMesh.h>
#include <VisualizationSDK/SurfaceScalarOverlay.h>

#include "ProjectSceneEnvironment.h"

namespace simulation_project
{
    struct ProjectDocument;
}

class QPainter;
struct RobotCollisionProxyRequest;
struct RobotCollisionProxyQualitySummary;
struct RobotCollisionRobotSummary;
struct ProjectScenePickResult;
struct ProjectSceneTrianglePickResult;

enum class ProjectSceneInteractionMode
{
    Browse,
    SelectRobot,
    SelectLink,
    SelectMount,
    SelectAttachment,
    EditTransformPreview,
    EditCollisionProxy,
    SelectCollisionTarget
};

enum class ProjectSceneCameraView
{
    Home,
    Isometric,
    Front,
    Back,
    Left,
    Right,
    Top,
    Bottom
};

class ProjectScene : public smrobot::visualization::ICustomMeshScene
{
public:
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
        bool captureSpeedSamePoll = false;
        double captureSpeedMmS = -1.0;
        double captureAccelerationMps2 = std::numeric_limits<double>::quiet_NaN();
        bool captureAccelerationApproximate = false;
        float captureSpeedRatio = -2.f; // -2: normal trajectory, -1: unknown speed
        double captureLabelX = 0.0;
        double captureLabelY = 0.0;
        double captureLabelZ = 0.0;
        // Explicit coating target in world coordinates (meters).
        bool hasTcpPoint = false;
        double tcpPointX = 0.0;
        double tcpPointY = 0.0;
        double tcpPointZ = 0.0;
    };

    void drawTrajectoryKinematicsLabels(QPainter& painter, int width, int height,
        bool showSpeed, bool showAcceleration,
        const std::vector<CoatingTrajectoryPreviewPoint>* predicted = nullptr) const;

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
        std::string objectId;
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

    struct DebugLineSegment
    {
        simulation_project::Vec3Desc startWorld;
        simulation_project::Vec3Desc endWorld;
        simulation_project::ColorDesc color{ 1.0, 0.78, 0.12, 1.0 };
    };

    struct DebugLineOverlay
    {
        std::string ownerId;
        std::string overlayId;
        std::vector<DebugLineSegment> segments;
        bool visible = true;
    };
    struct RobotJointInfo
    {
        std::string jointName;
        std::string jointType;
    };

    struct RobotLinkGroup
    {
        std::string robotId;
        std::string robotName;
        std::vector<std::string> links;
        std::vector<std::string> joints;
        std::vector<RobotJointInfo> movableJoints;
    };

    struct SceneObjectGroup
    {
        std::string objectId;
        std::string objectName;
    };

    struct PointCloudGroup
    {
        std::string pointCloudId;
        std::string pointCloudName;
    };

    struct RobotLinkMaterialInfo
    {
        std::string robotId;
        std::string linkName;
        std::string partUid;
        std::string meshPath;
        std::string source;
        std::string overrideState;
        float r = 0.0f;
        float g = 0.0f;
        float b = 0.0f;
        float a = 1.0f;
        std::size_t subMeshCount = 0;
    };

    struct SprayMeasurement
    {
        bool valid = false;
        double distanceMeters = 0.0;
        double angleDegrees = 0.0;
        std::string errorMessage;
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

    struct CollisionDetectorInfo
    {
        struct Vec3Info
        {
            double x = 0.0;
            double y = 0.0;
            double z = 0.0;
        };

        struct ContactInfo
        {
            std::string bodyA;
            std::string bodyB;
            Vec3Info position;
            Vec3Info normal;
            double penetrationDepth = 0.0;
        };

        struct NearestInfo
        {
            bool valid = false;
            std::string state = "NotComputed";
            std::string reason;
            std::string bodyA;
            std::string bodyB;
            Vec3Info pointA;
            Vec3Info pointB;
            double distance = 0.0;
        };

        std::string id;
        std::string name;
        std::string type;
        bool enabled = true;
        bool visible = true;
        bool active = false;
        bool valid = true;
        std::string errorMessage;
        std::size_t includePairCount = 0;
        std::size_t effectiveIncludePairCount = 0;
        std::size_t contactCount = 0;
        bool inCollision = false;
        double minDistance = 0.0;
        double lastCheckMs = 0.0;
        double lastDistanceMs = 0.0;
        double lastQueryMs = 0.0;
        double frameRobotPoseMs = 0.0;
        double frameCollisionWorldUpdateMs = 0.0;
        double frameOverlayMs = 0.0;
        double frameOverlayHighlightMs = 0.0;
        double frameOverlayDebugBuildMs = 0.0;
        double frameOverlayVariantFilterMs = 0.0;
        double frameOverlayDebugSubmitMs = 0.0;
        double frameOverlayAuxFramesMs = 0.0;
        std::size_t frameOverlayDetectorCount = 0;
        std::size_t frameOverlayGeometryCount = 0;
        std::size_t frameOverlayContactCount = 0;
        std::size_t frameOverlayNearestCount = 0;
        std::size_t frameOverlayPrimitiveEstimate = 0;
        std::size_t frameOverlayLineEstimate = 0;
        std::string firstPairA;
        std::string firstPairB;
        bool hasResult = false;
        std::vector<ContactInfo> contacts;
        NearestInfo nearest;
    };

    struct ToolAttachmentInfo
    {
        std::string id;
        std::string name;
        std::string attachmentKind;
        std::string assetKind;
        std::string assetType;
        std::string functionalFrameType;
        std::string robotMountId;
        std::string toolAssetId;
        std::string mountFrameId;
        std::string assetId;
        std::string linkName;
        std::string visualPath;
        bool enabled = true;
        bool visible = true;
        bool active = false;
    };
    using MountedAttachmentInfo = ToolAttachmentInfo;

    struct ToolFrameVisibility
    {
        bool link = false;
        bool robotMount = false;
        bool toolMount = true;
        bool visual = true;
        bool tcp = true;
        bool sensorPreview = true;
    };

    struct CameraInfo
    {
        std::string attachmentId;
        std::string name;
        std::string robotId;
        std::string linkName;
        int width = 640;
        int height = 480;
        bool enabled = true;
    };

    ProjectScene();
    ~ProjectScene();

    ProjectScene(const ProjectScene&) = delete;
    ProjectScene& operator=(const ProjectScene&) = delete;

    bool initialize();
    void setProjectDocument(
        const simulation_project::ProjectDocument& document,
        const std::filesystem::path& basePath);
    const std::filesystem::path& projectBasePath() const;
    simulation_project::ProjectDocument runtimeDocumentSnapshot() const;
    void setDefaultBackgroundColor(const simulation_project::ColorDesc& color);
    void setEnvironmentPreset(ProjectSceneEnvironmentPreset preset);
    ProjectSceneEnvironmentPreset environmentPreset() const;
    bool setEnvironmentSelection(const ProjectSceneEnvironmentSelection& selection, std::string* error = nullptr);
    ProjectSceneEnvironmentSelection environmentSelection() const;
    bool refreshCollisionConfiguration(
        const simulation_project::ProjectDocument& document,
        const std::filesystem::path& basePath);
    bool setToolAssetPreview(
        const simulation_project::AttachmentAssetDesc& asset,
        const std::filesystem::path& basePath);
    bool isInitialized() const;

    void resize(int width, int height);
    void update(double timeSeconds, bool updateCollisionPresentation = true);
    // Requery current geometry without advancing playback or submitting duplicate overlays.
    void refreshCollisionPresentation(bool submitOverlays = true, bool query = true);
    bool renderRobotJointPreview(const std::string& robotId,
        const std::vector<std::string>& names, const std::vector<double>& values);
    void setNativePlanningPresentation(bool active);
    void rebuildNativeVirtualBaffles();
    std::string nativeVirtualBaffleStatus();
    void rebuildVirtualBaffles();
    std::string virtualBaffleStatus();
    bool virtualBafflesVisible() const;
    void setVirtualBafflesVisible(bool visible);
    void setCollisionSprayPreview(const std::vector<Eigen::Vector3d>& targets,
        const std::vector<Eigen::Vector3d>& tcp, bool targetPoints, bool targetLine,
        bool tcpPoints, bool tcpLine);
    void setCollisionSprayCenter(const Eigen::Vector3d& position, bool visible);
    void setSprayReferencePaths(const std::vector<Eigen::Vector3d>& input, const std::vector<Eigen::Vector3d>& targets);
    std::vector<Eigen::Vector3d> workpieceSprayHits(const std::vector<Eigen::Vector3d>& origins,
        const std::vector<Eigen::Vector3d>& directions, const std::string& workpieceId = {}) const;
    void setSprayDirectionArrow(const Eigen::Vector3d& origin, const Eigen::Vector3d& target, bool visible,
        bool tcpAxisHint = false);
    ProjectSceneTrianglePickResult pickTriangleScreenPoint(int x, int y) const;
    void render();
    void focusCoatingObject(const std::string& objectId, double duration = 0.3);
    void setCoatingAnalysisView(bool active);
    bool setCoatingWorkpieceView(const std::string& objectId);
    void clearCoatingModelVisibility(const std::string& objectId);
    void setCoatingModelVisibilities(const std::unordered_map<std::string, bool>& visibility);
    bool setCoatingModelVisible(const std::string& objectId, bool visible);
    void clearCoatingPredictionDebugState();
    void setCoatingPredictionDebugVisibility(
        const CoatingPredictionDebugVisibility& visibility);
    void setCoatingPredictionDebugState(const CoatingPredictionDebugState& state);
    bool setCoatingTrajectoryPreviewVisible(
        bool visible,
        bool showTrajectoryLines = true,
        bool showSprayPointFrames = true,
        bool showTcpPoints = false);
    std::vector<CoatingTrajectoryPreviewPoint> trajectoryPreviewPoints() const;
    void setCoatingTrajectoryPreview(
        const std::vector<CoatingTrajectoryPreviewPoint>& points,
        bool visible,
        bool showTrajectoryLines = true,
        bool showSprayPointFrames = true,
        bool showTcpPoints = false);
    bool clearCoatingPredictionModel(const std::string& objectId);
    bool setCoatingPredictionModel(
        const std::string& objectId,
        const assetcore::ModelDesc& model,
        std::string* errorMessage = nullptr);
    bool applySurfaceScalarOverlayModel(
        const smrobot::visualization::SurfaceScalarOverlay& overlay,
        const assetcore::ModelDesc& model,
        std::string* errorMessage = nullptr,
        bool blackOutsideRange = false);
    std::vector<CameraInfo> cameras() const;
    bool renderCameraFrame(
        const std::string& attachmentId,
        int width,
        int height,
        std::vector<unsigned char>& rgbaPixels,
        std::string* errorMessage = nullptr);

    void onMouseMove(float dx, float dy, int button);
    void onScroll(float delta);
    void setCameraView(ProjectSceneCameraView view);
    void setSprayInspectionMeasurement(const SprayMeasurement& measurement,
        const std::string& robotId = {}, bool previewToolAtTcp = false);
    void focusSprayInspection();
    void focusMountFrameLink(const std::string& robotId, const std::string& linkName);
    void clearMountFrameLinkFocus();
    void focusObjectFrameObject(const std::string& objectId);
    void clearObjectFrameObjectFocus();
    void focusMountedAttachment(const std::string& attachmentId);
    void clearMountedAttachmentFocus();
    void previewObjectCollisionModelVariant(
        const std::string& objectId,
        const std::string& variantId);
    void clearObjectCollisionModelVariantPreview();
    void previewCollisionPairTargets(
        const std::string& robotAId,
        const std::string& linkAName,
        const std::string& objectAId,
        const std::string& attachmentAId,
        const std::string& robotBId,
        const std::string& linkBName,
        const std::string& objectBId,
        const std::string& attachmentBId);
    void setInteractionMode(ProjectSceneInteractionMode mode);
    ProjectSceneInteractionMode interactionMode() const;
    ProjectScenePickResult pickScreenPoint(int x, int y) const;
    bool applySurfaceScalarOverlay(
        const smrobot::visualization::SurfaceScalarOverlay& overlay,
        std::string* errorMessage = nullptr,
        bool blackOutsideRange = false);
    bool setSurfaceScalarOverlayVisible(const std::string& objectId, bool visible);
    bool clearSurfaceScalarOverlay(const std::string& objectId);
    void setTrajectoryControlPointOverlay(
        const std::string& trajectoryId,
        const std::vector<simulation_project::TransformDesc>& controlPoints, bool showPoints = true, bool showOrientations = false);
    void setTrajectoryControlPointLineVisible(bool visible);
    void setTrajectoryDerivedPointOverlays(
        const std::string& trajectoryId,
        const std::vector<simulation_project::TransformDesc>& surfacePoints, bool surfaceVisible,
        bool surfaceLineVisible,
        const std::vector<simulation_project::TransformDesc>& offsetPoints, bool offsetVisible,
        bool offsetLineVisible);
    void setTrajectoryHighlightRange(int first, int last);
    void clearTrajectoryControlPointOverlay(const std::string& trajectoryId = std::string());
    smrobot::visualization::SurfaceScalarProbeResult probeSurfaceScalarAtScreenPoint(
        const std::string& objectId,
        int x,
        int y) const;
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
    void setShowCollisionGeometry(bool visible);
    void setSelectedLink(const std::string& robotId, const std::string& linkName);
    void setSelectedJointFrame(const std::string& robotId, const std::string& jointName);
    bool setVisibleRobotCollisionVariant(
        const std::string& robotId,
        const std::string& linkName,
        const std::string& variantId);
    std::string visibleRobotCollisionVariant(
        const std::string& robotId,
        const std::string& linkName) const;
    void setSelectedRobotMount(
        const std::string& robotId,
        const std::string& linkName,
        const std::string& robotMountId);
    void setSelectedSceneObject(const std::string& objectId);
    void setSelectedObjectFrame(
        const std::string& objectId,
        const std::string& frameId);
    bool setSelectedMountedAttachment(const std::string& attachmentId);
    bool setSelectedToolAttachment(const std::string& attachmentId);
    bool setActivePreviewRobotMount(const std::string& robotMountId);
    bool setPreviewRobotMountTransform(
        const std::string& robotMountId,
        const simulation_project::TransformDesc& transform);
    bool setPreviewMountedAttachmentTransform(
        const std::string& attachmentId,
        const simulation_project::TransformDesc& transform);
    bool setPreviewAttachmentAsset(const simulation_project::AttachmentAssetDesc& asset);
    bool setPreviewRobotMountLink(
        const std::string& robotMountId,
        const std::string& linkName);
    bool upsertPreviewRobotMount(const simulation_project::RobotMountDesc& mount);
    bool removePreviewRobotMount(const std::string& robotMountId);
    void setRobotMountFrameVisibility(bool selectedLinkFrameVisible, bool mountFrameVisible);
    void setPinnedRobotMountFrames(const std::vector<std::string>& robotMountIds);
    bool setRobotBaseTransform(
        const std::string& robotId,
        const simulation_project::TransformDesc& transform);
    bool setRobotJointValue(
        const std::string& robotId,
        const std::string& jointName,
        double value);
    bool setRobotJointValues(const std::string& robotId,
        const std::vector<std::string>& jointNames, const std::vector<double>& values);
    // FANUC native deg/mm to model joints; numbered axes and the shipped M710 serial coupling are resolved here.
    bool setRobotControllerJointValuesByDof(const std::string& preferredRobotId,
        const std::vector<double>& values, std::string* matchedRobotId = nullptr);
    bool setRobotJointValuesByDof(const std::vector<double>& values, std::string* matchedRobotId = nullptr);
    bool robotJointValue(
        const std::string& robotId,
        const std::string& jointName,
        double& value) const;
    bool setRobotAutoMotion(
        const std::string& robotId,
        bool enabled,
        double amplitude,
        double speed);
    bool setSceneObjectTransform(
        const std::string& objectId,
        const simulation_project::TransformDesc& transform);
    // Runtime-only visibility override. It is reapplied whenever the scene
    // refreshes its normal focus and document visibility state.
    void setFreeformPlanningViewActive(bool active);
    bool sceneRobotVisible(const std::string& robotId, bool& visible) const;
    bool sceneMountedAttachmentVisible(const std::string& attachmentId, bool& visible) const;
    bool setSceneObjectVisibilityOverride(const std::string& objectId, bool visible);
    bool clearSceneObjectVisibilityOverride(const std::string& objectId);
    void clearSceneObjectVisibilityOverrides();
    bool sceneObjectVisible(const std::string& objectId, bool& visible) const;
    bool removeSceneObject(const std::string& objectId);
    bool previewSceneObjectTransform(
        const std::string& objectId,
        const simulation_project::TransformDesc& transform);
    bool setPreviewObjectFrameTransform(
        const std::string& objectId,
        const std::string& frameId,
        const simulation_project::TransformDesc& transform);
    bool upsertPreviewObjectFrame(
        const std::string& objectId,
        const simulation_project::ObjectFrameDesc& frame);
    bool setRobotMountTransform(
        const std::string& robotMountId,
        const simulation_project::TransformDesc& transform);
    bool setMountedAttachmentTransform(
        const std::string& attachmentId,
        const simulation_project::TransformDesc& transform);
    bool setToolAttachmentTransform(
        const std::string& attachmentId,
        const simulation_project::TransformDesc& transform);
    bool setToolAssetMountToVisual(
        const std::string& assetId,
        const simulation_project::TransformDesc& transform);
    bool setToolAssetTcp(
        const std::string& assetId,
        const simulation_project::TransformDesc& transform);
    bool setToolAssetPreviewMountToVisual(
        const simulation_project::TransformDesc& transform);
    bool setToolAssetPreviewTcp(
        const simulation_project::TransformDesc& transform);
    bool cycleToolAttachment(bool reverse);
    bool cycleMountedAttachment(bool reverse);
    bool setActiveMountedAttachment(const std::string& id);
    bool setActiveToolAttachment(const std::string& id);
    void setActiveToolFrameRobot(const std::string& robotId);
    void setToolFrameVisibility(const ToolFrameVisibility& visibility);
    using RobotForwardKinematics = std::function<Eigen::Isometry3d(const std::vector<double>&)>;
    // Owns an independent model/instance; evaluating it never moves the displayed robot.
    RobotForwardKinematics robotForwardKinematics(const std::string& robotId,
        const std::vector<std::string>& jointNames, bool includeTool) const;
    bool endEffectorWorldTransform(const std::string& robotId, Eigen::Isometry3d& pose) const;
    void setSprayDirectionNegativeZ(bool negativeZ);
    void setSprayRangeVisible(const std::string& robotId, bool visible);
    // Transient playback overlay. Disabling or changing robots discards its samples.
    void setEndEffectorTraceVisible(const std::string& robotId, bool visible);
    void clearEndEffectorTrace();
    void appendEndEffectorTraceSample();
    void setTelemetryEndEffectorTraceVisible(bool visible);
    void clearTelemetryEndEffectorTrace();
    void appendTelemetryEndEffectorTraceSample(const std::string& robotId);
    std::size_t telemetryEndEffectorTracePointCount() const;
    struct EndEffectorTraceState {
        bool enabled = false;
        std::string robotId;
        std::size_t pointCount = 0;
        std::size_t revision = 0;
        bool valid = false;
    };
    EndEffectorTraceState endEffectorTraceState() const;
    void appendEndEffectorTraceJointPath(const std::string& robotId,
        const std::vector<std::string>& jointNames,
        const std::vector<std::vector<double>>& samples);
    std::size_t endEffectorTracePointCount() const;
    // Measures a supplied world TCP without moving any runtime robot.
    SprayMeasurement sprayMeasurementAtPose(const Eigen::Isometry3d& tcp,
        const std::string& targetId, bool negativeZ) const;
    SprayMeasurement sprayMeasurement(
        const std::string& robotId,
        const std::string& targetId = "A") const;
    std::string activeMountedAttachmentId() const;
    std::string activeToolAttachmentId() const;
    std::vector<MountedAttachmentInfo> mountedAttachments() const;
    std::vector<ToolAttachmentInfo> toolAttachments() const;
    bool robotLinkTransform(const std::string& robotId, const std::string& linkName,
        simulation_project::TransformDesc& transform) const;
    bool mountedAttachmentPoses(const std::string& attachmentId,
        simulation_project::TransformDesc& visual, simulation_project::TransformDesc& tcp) const;
    std::vector<RobotLinkMaterialInfo> robotLinkMaterials(
        const std::string& robotId,
        const std::string& linkName) const;
    const std::vector<RobotLinkGroup>& robotLinks() const;
    const std::vector<SceneObjectGroup>& sceneObjects() const;
    const std::vector<PointCloudGroup>& pointClouds() const;
    std::vector<CollisionDetectorInfo> collisionDetectors() const;
    bool collisionQueriesEnabled() const;
    bool setCollisionQueriesEnabled(bool enabled);
    bool setActiveCollisionDetector(const std::string& id);
    bool setActiveCollisionDetectorOnly(bool enabled);
    bool refreshCollisionDetectorNearest(const std::string& id);
    bool setCollisionDetectorEnabled(const std::string& id, bool enabled);
    bool setCollisionDetectorVisible(const std::string& id, bool visible);
    bool updateCollisionDetectorRuntimeOptions(const simulation_project::CollisionDetectorDesc& desc);
    bool applyToolTcpDocument(const simulation_project::ProjectDocument& document);
    void setToolTcpPreview(const std::string& attachmentId, const simulation_project::TransformDesc& pose);
    void clearToolTcpPreview();
    bool setSelectedToolTcp(const std::string& assetId, const std::string& frameId);
    std::vector<Eigen::Isometry3d> selectedToolTcpPreviewPoses() const;
    bool applyUserCoordinateFrameDocument(const simulation_project::ProjectDocument& document);
    bool rebuildCollisionDetectorsFromDocument(const simulation_project::ProjectDocument& document);
    bool removeCollisionDetector(const std::string& id);
    bool generateRobotCollisionProxy(
        const std::string& robotId,
        const std::string& linkName,
        const std::string& proxyType,
        simulation_project::CollisionElementOverrideDesc& element) const;
    bool generateRobotCollisionProxies(
        const std::string& robotId,
        const std::string& linkName,
        const RobotCollisionProxyRequest& request,
        std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const;
    bool generateRobotCollisionProxiesFromExistingCollision(
        const std::string& robotId,
        const std::string& linkName,
        const RobotCollisionProxyRequest& request,
        std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const;
    bool generateRobotCollisionProxiesFromExistingCollision(
        const std::string& robotId,
        const RobotCollisionProxyRequest& request,
        std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const;
    bool generateRobotCollisionCoacdFromVisual(
        const std::string& robotId,
        const std::string& linkName,
        std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const;
    bool generateRobotCollisionCoacdFromExistingCollision(
        const std::string& robotId,
        const std::string& linkName,
        std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const;
    bool generateObjectCollisionCoacdFromVisual(
        const std::string& objectId,
        std::vector<simulation_project::ObjectCollisionElementOverrideDesc>& elements) const;
    bool evaluateRobotCollisionProxyQuality(
        const std::string& robotId,
        const std::string& linkName,
        const RobotCollisionProxyRequest& request,
        const std::vector<simulation_project::CollisionElementOverrideDesc>& elements,
        bool useExistingCollisionInput,
        RobotCollisionProxyQualitySummary& summary) const;
    bool generateMissingRobotCollisionProxies(
        const std::string& robotId,
        const std::string& proxyType,
        std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const;
    bool generateMissingRobotCollisionProxies(
        const std::string& robotId,
        const RobotCollisionProxyRequest& request,
        std::vector<simulation_project::CollisionElementOverrideDesc>& elements) const;
    RobotCollisionRobotSummary robotCollisionSummary(
        const std::string& robotId) const;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};
