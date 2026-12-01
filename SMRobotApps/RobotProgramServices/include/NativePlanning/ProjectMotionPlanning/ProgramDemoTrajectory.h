#pragma once

#include <NativePlanning/ProjectMotionPlanning/TrajectoryInverseKinematics.h>
#include <QJsonObject>
#include <functional>

namespace rws_native_program {

enum class ProgramDemoInterpolation { Legacy, Linear, GeometricCnt, LocalBezierCnt };
enum class ProgramDemoTiming { Legacy, Fanuc8ms, FanucCntV2 };

struct ProgramDemoMove {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    char motion = 'L';
    double speed = 50; // L: mm/s; J: percent.
    double cnt = 0;
    bool fine = true;
    int target = 0;
    int accPercent = 100;
};

struct ProgramDemoSample {
    robottrajectory::TimedCartesianPoint point;
    std::size_t move = 0;
    bool jointArrival = false;
    bool calibrated = false;
};

struct ProgramDemoTcpKinematics {
    double time = 0;
    double speed = 0; // m/s
    double acceleration = 0; // Signed derivative of TCP speed, m/s^2.
    Eigen::Vector3d position = Eigen::Vector3d::Zero(); // World TCP position, meters.
};

struct ProgramDemoCalibration {
    struct Corner {
        std::size_t move = 0;
        double referenceScale = 0, turn = 0;
        double requestedTrim = 0, segmentLimit = 0, actualTrim = 0;
        bool lengthLimited = false;
    };
    std::vector<Corner> localCorners;
    std::size_t referenceSpeedClamped = 0;
    std::size_t matchedWindows=0, appliedWindows=0, calibratedSamples=0;
    std::size_t outsideDomain=0, incompatibleModel=0, rejectedSeams=0;
    double maxSeamCorrection=0;
    std::size_t extendedPatches=0;
};

struct ProgramDemoResult {
    robottrajectory::JointTrajectory trajectory;
    std::vector<ProgramDemoTcpKinematics> tcpKinematics;
    std::size_t candidateCount = 0, truncatedLayers = 0, blendedCorners = 0;
    double maxPositionError = 0, maxOrientationError = 0, maxJointDelta = 0;
    double maxLinearJointDelta = 0, maxInterpolationPositionError = 0, maxInterpolationOrientationError = 0;
    std::string ikBackend = "cpu", ikBackendDetail;
    std::size_t gpuBatches = 0, gpuSeedCount = 0, maxGpuBatchSeedCount = 0;
    double ikSeconds = 0;
    ProgramDemoCalibration calibration;
};

// Approximate native visual program execution. No pose optimization or controller commands.
class ProgramDemoTrajectory {
public:
    static constexpr int defaultFrameRate = 125;
    static constexpr const char* fanucTimingVersion() { return "fanuc-8ms-dual-boxcar-v1"; }
    static constexpr const char* fanucCntV2TimingVersion() { return "fanuc-itp-dual-boxcar-v2-ordered-rotation"; }
    static constexpr const char* localCntAlgorithmVersion() { return "surrogate-setback-quadratic-bezier-v2"; }
    // SHA256 of the unchanged CntTrajectorySurrogateData.h coefficient asset.
    static constexpr const char* localCntModelHash() { return "9152e975f6c8a464a20d53945f494cf779e75b58d0f521616d7aa18fc3c88f57"; }
    using Progress = std::function<void(int, std::size_t, std::size_t)>;
    static rws_native_planning::CartesianMultiIkOptions ikModel(
        const simulation_project::ProjectDocument&, const std::filesystem::path&,
        const std::string&, const std::vector<std::string>&, const std::vector<double>&,
        const std::function<Eigen::Isometry3d(const std::vector<double>&)>&);
    static std::vector<ProgramDemoSample> sample(const std::vector<ProgramDemoMove>& moves,
        int frameRate, std::size_t& blendedCorners, const std::function<bool()>& cancelled = {},
        ProgramDemoCalibration* calibration = nullptr,
        const std::function<Eigen::Isometry3d(const std::vector<double>&)>& actualFk = {},
        ProgramDemoInterpolation interpolation = ProgramDemoInterpolation::Legacy,
        ProgramDemoTiming timing = ProgramDemoTiming::Legacy);
    static std::vector<ProgramDemoTcpKinematics> tcpKinematics(
        const robottrajectory::JointTrajectory& trajectory,
        const std::function<Eigen::Isometry3d(const std::vector<double>&)>& actualFk,
        const std::function<bool()>& cancelled = {});
    static rws_native_planning::StoredMotionPlan select(
        rws_native_planning::CartesianMultiIkResult candidates, const std::vector<double>& start,
        const std::function<bool()>& cancelled = {});
    static ProgramDemoResult prepare(const simulation_project::ProjectDocument& document,
        const std::filesystem::path& basePath, const std::string& robotId,
        const std::vector<std::string>& names, const std::vector<ProgramDemoMove>& moves,
        const std::vector<double>& start,
        const std::function<Eigen::Isometry3d(const std::vector<double>&)>& actualFk,
        int frameRate = 30, const std::function<bool()>& cancelled = {}, const Progress& progress = {},
        const std::string& backendOverride = {}, bool failFast = false,
        ProgramDemoInterpolation interpolation = ProgramDemoInterpolation::Legacy,
        ProgramDemoTiming timing = ProgramDemoTiming::Legacy);
};
}
