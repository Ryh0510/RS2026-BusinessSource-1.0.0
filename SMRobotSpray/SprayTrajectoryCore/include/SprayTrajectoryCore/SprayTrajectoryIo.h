#pragma once

#include <SprayTrajectoryCore/SprayTrajectory.h>

#include <filesystem>
#include <string>
#include <vector>

namespace spraytrajectory
{
    struct SprayTrajectoryLoadOptions
    {
        double lengthScaleToMeters{ 1.0e-3 };
        double velocityScaleToMetersPerSecond{ 1.0e-3 };
        double accelerationScaleToMetersPerSecondSquared{ 1.0e-3 };
        std::string processId{ "paper_gaussian" };
        bool ignorePointTimestamps{ false };
        // Numbered DO controlling gun state. A DO explicitly labeled SPRAY needs no mapping.
        int fanucSprayOutput{ -1 };
    };

    struct SprayTrajectoryLoadResult
    {
        SprayTrajectory trajectory;
        std::vector<std::string> warnings;
        bool success{ false };
    };

    class SprayTrajectoryIo
    {
    public:
        // Robot programs define millimetre positions and mm/s speeds. Text
        // trajectories continue to use the caller-supplied unit scales.
        static bool isRobotProgram(const std::filesystem::path& path);
        static SprayTrajectoryLoadResult loadFile(
            const std::filesystem::path& path,
            const SprayTrajectoryLoadOptions& options = {});

        static SprayTrajectoryLoadResult loadText(
            const std::filesystem::path& path,
            const SprayTrajectoryLoadOptions& options = {});

        static SprayTrajectoryLoadResult loadPointText(
            const std::filesystem::path& path,
            const SprayTrajectoryLoadOptions& options = {});
    };
}
