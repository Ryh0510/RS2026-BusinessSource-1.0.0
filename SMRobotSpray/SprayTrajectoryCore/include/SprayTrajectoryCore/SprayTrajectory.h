#pragma once

#include <RobotTrajectoryCore/RobotTrajectory.h>
#include <SprayTrajectoryCore/FanucKinematics/FanucKinematicModel.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <string>
#include <vector>

namespace spraytrajectory
{
    enum class SprayPathPointType
    {
        Regular = 0,
        AirMove = 1
    };

    enum class TrajectoryKinematicMode
    {
        IdealLinear = 0,
        CNTv1 = 1,
        Fanuc8ms = CNTv1,
        CNTv2 = 2
    };

    struct SprayProcessState
    {
        std::string processId;
        bool sprayEnabled{ false };
    };

    struct SprayPathPoint
    {
        double time{ 0.0 };
        Eigen::Isometry3d tcpPose = Eigen::Isometry3d::Identity();
        std::vector<double> jointValues;
        bool sprayEnabled{ false };
        std::string processId;
        double targetDistance{ 0.0 };
        Eigen::Vector3d targetNormal = Eigen::Vector3d::UnitZ();
        int workpieceRegionId{ -1 };
        double velocity{ 0.0 };
        double acceleration{ 0.0 };
        SprayPathPointType pointType{ SprayPathPointType::Regular };
        // Controller metadata for the move arriving at this target.
        int cntValue{ 100 };
        bool isFineTermination{ false };
        int accPercent{ 100 };
        bool isJointMove{ false };
        bool hasExplicitCntValue{ false };
        // PAQ column 11 identifies geometric boundary/transition points independently of gun state.
        int sourcePointRole{ 0 };
    };

    struct SpraySegment
    {
        std::vector<SprayPathPoint> points;
        std::string processId;
        bool sprayEnabled{ true };
        int passIndex{ 0 };
    };

    class SprayTrajectory
    {
    public:
        std::string name;
        robottrajectory::CartesianTrajectory baseCartesianTrajectory;
        std::vector<SpraySegment> segments;

        bool empty() const;
        double duration() const;
        std::vector<SprayPathPoint> flattenedPoints() const;
    };

    struct SprayTrajectorySample
    {
        double time{ 0.0 };
        Eigen::Isometry3d tcpPose = Eigen::Isometry3d::Identity();
        std::vector<double> jointValues;
        bool sprayEnabled{ false };
        std::string processId;
        double targetDistance{ 0.0 };
        Eigen::Vector3d targetNormal = Eigen::Vector3d::UnitZ();
        int workpieceRegionId{ -1 };
        double velocity{ 0.0 };
        double acceleration{ 0.0 };
        SprayPathPointType pointType{ SprayPathPointType::Regular };
    };

    class SprayTrajectorySampler
    {
    public:
        static std::vector<SprayTrajectorySample> sample(
            const SprayTrajectory& trajectory,
            double timeStep);

        static std::vector<SprayTrajectorySample> sample(
            const SprayTrajectory& trajectory,
            double timeStep,
            TrajectoryKinematicMode mode,
            const FanucKinematicProfile& profile = FanucKinematicProfile::default10kgGunAcc100(),
            const FanucCntV2Options& cntV2 = {});

        // Return the source trajectory points without resampling. This is the
        // stable counterpart to sample() for prediction paths that must retain
        // the original timing and process boundaries.
        static std::vector<SprayTrajectorySample> originalSamples(
            const SprayTrajectory& trajectory);

        static SprayTrajectorySample evaluate(
            const SprayTrajectory& trajectory,
            double time);
    };
}
