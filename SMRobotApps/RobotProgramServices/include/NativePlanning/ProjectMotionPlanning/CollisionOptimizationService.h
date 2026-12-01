#pragma once

#include <NativePlanning/ProjectMotionPlanning/RobotProgramExport.h>
#include <SimulationProject/ProjectDocument.h>
#include <QByteArray>
#include <QJsonArray>
#include <QJsonObject>
#include <QString>
#include <QStringList>
#include <QVector>
#include <array>
#include <filesystem>
#include <optional>
#include <functional>
#include <string>
#include <vector>

namespace rws_native_planning {

struct CollisionTrajectoryChoiceItem {
    QString id;
    QString label;
};

struct CollisionEndpointItem {
    enum class Kind { Link, Attachment, Workpiece };
    Kind kind = Kind::Link;
    QString id;
    QString label;
    bool selected = true;
};

struct CollisionOptimizationParams {
    QString trajectory;
    QVector<CollisionEndpointItem> endpoints;
    bool virtualBafflesVisible = true;
    bool livePreview = true;
    bool clearanceEnabled = true;
    double clearanceMm = 8.0;
    QString scoring = QStringLiteral("production");
    bool uniformSpray = false;
    double sprayMm = 0.0;
    QString sprayInputKind = QStringLiteral("preserve");
    int sprayAxisSign = -1;
    bool lowerFollowsGlobal = true;
    bool upperFollowsGlobal = true;
    double lowerSprayMm = 50.0;
    double upperSprayMm = 50.0;
    int middleCnt = 100;
    int transitionCnt = 100;
    double adjustmentMm = 20.0;
    QString forwardAxis = QStringLiteral("+X");
    int pointSearchRounds = 16;
    bool precisionSearchEnabled = false;
    double stepAngleDeg = 3.0;
    double stepDistanceMm = 3.0;
    double rollStepDeg = 3.0;
};

struct CollisionOptimizationImportResult {
    QString id;
    int pointCount = 0;
    bool containsLsSpline = false;
    simulation_project::ProjectExtensionDesc extension;
};

struct CollisionOptimizationExportResult {
    QString filePath;
    int pointCount = 0;
    bool qualified = false;
};

struct CollisionOptimizationPreparedJob {
    simulation_project::ProjectDocument scene;
    std::filesystem::path base;
    std::filesystem::path directory;
    QJsonObject request;
    QJsonObject source;
    QString trajectory;
    QString robotId;
    std::vector<std::string> jointNames;
    std::vector<double> initialJointValues;
    QByteArray sceneIdentity;
    QByteArray identity;
    QString committedTrajectory;
    bool resumedFromCheckpoint = false;
};

struct CollisionOptimizationProgressEvent {
    int percent = -1;
    QString liveSummary;
    std::vector<double> previewJoints;
    bool hasPreviewJoints = false;
    bool hasSprayCenterUpdate = false;
    std::optional<std::array<double, 3>> sprayCenterWorld;
    std::size_t gpuCalls = 0;
    std::size_t gpuSeeds = 0;
    int openmpWorkers = 0;
};

struct CollisionOptimizationOutcomeSummary {
    bool qualifiedAndReadyToCommit = false;
    bool canResume = false;
    QString statusMessage;
};

class CollisionOptimizationService {
public:
    static QVector<CollisionTrajectoryChoiceItem> listTrajectories(
        const simulation_project::ProjectDocument& document);
    static QString activeTrajectoryId(const simulation_project::ProjectDocument& document);
    static QJsonObject readTrajectory(const simulation_project::ProjectDocument& document,
        const QString& id);
    static QString resolveRobotForRecord(const simulation_project::ProjectDocument& document,
        const QJsonObject& record,
        const QString& selectedRobotFallback = {});
    static QString resolveRobotForTrajectory(const simulation_project::ProjectDocument& document,
        const QString& trajectoryId,
        const QString& selectedRobotFallback = {});

    static QVector<CollisionEndpointItem> buildEndpoints(
        const simulation_project::ProjectDocument& document,
        const std::filesystem::path& basePath,
        const QString& trajectoryId,
        const QString& selectedRobotFallback = {},
        const QStringList& knownLinkNames = {});

    static QJsonObject buildSprayPreview(QJsonObject record, const CollisionOptimizationParams& params);

    static CollisionOptimizationParams inferDefaults(
        const simulation_project::ProjectDocument& document,
        const QString& trajectoryId,
        bool virtualBafflesVisible = true);

    static simulation_project::ProjectDocument buildCollisionEnvironmentScene(
        simulation_project::ProjectDocument scene,
        const CollisionOptimizationParams& params,
        const QString& selectedRobotFallback = {},
        bool* hasValidPairSet = nullptr);

    static CollisionOptimizationImportResult prepareTrajectoryImport(
        const QString& filename,
        const QString& preferredRobot);
    static CollisionOptimizationImportResult prepareTrajectoryRecordImport(
        QJsonObject record,
        const QString& filename,
        const QString& preferredRobot);

    static QByteArray computeSceneGeometryIdentity(
        simulation_project::ProjectDocument scene,
        const std::filesystem::path& projectFilePath);
    static QByteArray computeJobIdentity(
        const simulation_project::ProjectDocument& scene,
        const std::filesystem::path& projectFilePath,
        const QString& trajectoryId);

    static CollisionOptimizationPreparedJob prepareJob(
        simulation_project::ProjectDocument scene,
        const std::filesystem::path& basePath,
        const std::filesystem::path& projectFilePath,
        const CollisionOptimizationParams& params,
        const QString& selectedRobotFallback = {},
        const std::vector<double>& liveJointValues = {});

    static CollisionOptimizationPreparedJob prepareContinuationJob(
        simulation_project::ProjectDocument scene,
        const std::filesystem::path& basePath,
        const std::filesystem::path& projectFilePath,
        const CollisionOptimizationParams& params,
        const QString& selectedRobotFallback,
        const std::vector<double>& liveJointValues,
        const CollisionOptimizationPreparedJob* previousJob,
        const QJsonObject& lastReport);

    static bool matchesJobInputs(
        const simulation_project::ProjectDocument& currentScene,
        const std::filesystem::path& projectFilePath,
        const CollisionOptimizationPreparedJob& job);
    static bool matchesSceneGeometryOnly(
        const simulation_project::ProjectDocument& currentScene,
        const std::filesystem::path& projectFilePath,
        const CollisionOptimizationPreparedJob& job);

    static QJsonObject executeJob(
        const CollisionOptimizationPreparedJob& job,
        const std::function<bool()>& cancelled,
        const std::function<void(const CollisionOptimizationProgressEvent&)>& onProgress = {});

    static bool isQualifiedReport(const QJsonObject& report);
    static CollisionOptimizationOutcomeSummary summarizeOutcome(
        const QJsonObject& report,
        bool wasPaused,
        bool wasCancelled,
        bool stale,
        std::size_t observedGpuCalls = 0,
        std::size_t observedGpuSeeds = 0,
        int observedOpenmpWorkers = 0);

    static QString buildCommittedTrajectory(
        const CollisionOptimizationPreparedJob& job,
        const QJsonObject& report,
        simulation_project::ProjectExtensionDesc& outExtension,
        bool intermediate = false);

    static bool hasExportableTrajectory(
        const simulation_project::ProjectDocument& document,
        const QString& selectedTrajectory,
        const CollisionOptimizationPreparedJob* latestJob);

    static CollisionOptimizationExportResult exportTrajectoryToFile(
        const QString& targetFilePath,
        const QString& format,
        const simulation_project::ProjectDocument& currentScene,
        const std::filesystem::path& basePath,
        const CollisionOptimizationParams& params,
        const QString& selectedRobotFallback,
        const CollisionOptimizationPreparedJob* latestJob,
        const QJsonObject& lastReport);

    static rws_native_program::TrajectoryConfiguration resolveFanucConfiguration(
        const simulation_project::ProjectDocument& document,
        const std::filesystem::path& basePath,
        const QString& robotId,
        const QJsonArray& jointNames);
    static QJsonObject attachVerifiedSolutions(
        const CollisionOptimizationPreparedJob& job,
        QJsonObject record,
        const QJsonObject& report);

    static constexpr const char* detectorId() noexcept { return "rws_collision_optimization"; }
};

} // namespace rws_native_planning
